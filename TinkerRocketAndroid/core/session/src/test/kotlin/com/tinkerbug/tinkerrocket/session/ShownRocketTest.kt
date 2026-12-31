package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.emptyFlow
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import org.junit.jupiter.api.io.TempDir
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Which rocket is on the dashboard, and that a tap on another one's row
 * switches the whole of it: the cards, the arrow, voice, the pyro test and the
 * rocket that the base station's radio follows (owner, 2026-12-27).  iOS twin:
 * ShownRocketTests.swift.
 */
class ShownRocketTest {

    @TempDir
    lateinit var folder: File

    // ── Setup ────────────────────────────────────────────────────────────

    /** A fleet as the app makes it, over boards that only say who they are. */
    private inner class Bench(val test: TestScope) {
        val known = KnownDeviceStore(InMemoryKnownStorage())
        private val boards = mutableMapOf<String, FakeFirmware>()
        val fleet: FleetManager<DeviceSession>

        init {
            lateinit var made: FleetManager<DeviceSession>
            made = FleetManager(
                scope = test.backgroundScope,
                scanner = object : BleScanner {
                    override fun advertisements(): Flow<BleAdvertisement> = emptyFlow()
                },
                transportFactory = object : TransportFactory {
                    override fun create(deviceId: String, autoConnect: Boolean) = boards.getValue(deviceId)
                },
                sessionFactory = object : FleetSessionFactory<DeviceSession> {
                    override fun create(
                        deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                        initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
                    ) = DeviceSession(
                        scope = test.backgroundScope, transport = transport, connectedDeviceName = advertisedName,
                        initialDeviceType = initialDeviceType, clock = { test.currentTime }, knownDevices = known,
                        onUserFocus = { rid -> made.recordFocus(deviceId, rid) },
                        onIdentity = { msg, pusher -> made.onIdentityReadback(deviceId, msg, pusher) },
                        onRocketFix = made::noteRocketFrame, fixLookup = made::lastValidRocketFix,
                        hiddenRockets = { made.hiddenRocketKeys.value },
                    ).also { it.start() }

                    override fun close(session: DeviceSession) = session.close()
                },
                knownDevices = known,
                nowMillis = { test.currentTime },
                takeOver = FleetManager<DeviceSession>::baseStationTakingOver,
            )
            fleet = made
        }

        private fun connect(id: String, identity: String, config: String? = null): FakeFirmware {
            val fw = FakeFirmware(test.backgroundScope).apply {
                configJson = config
                configPyroJson = null
                configIdentityJson = """{"type":"config_identity","uid":"$id",$identity}"""
                pushEchoWithConfig = false
            }
            boards[id] = fw
            fleet.connect(id)
            test.runCurrent()
            test.advanceTimeBy(1100)   // the identity lands
            test.runCurrent()
            return fw
        }

        /**
         * A base station on network 5. [sf]: its spreading factor, at 250 kHz
         * and 4/5; null while its settings are not read.
         */
        fun station(sf: Int? = 8): FakeFirmware = connect(
            "BASE", """"un":"Base","nid":5,"dt":"B"""",
            sf?.let { """{"type":"config","lsf":$it,"lbw":250,"lcr":5}""" },
        )

        fun board(id: Int, name: String): FakeFirmware =
            connect("BOARD$id", """"un":"$name","nid":5,"rid":$id,"dt":"R"""")

        fun FakeFirmware.hears(id: Int, name: String, state: String = "READY", flags: Int = 0) {
            emitTelemetryJson("""{"rid":$id,"run":"$name","st":"$state","fs":$flags,"h":1}""")
            test.runCurrent()
        }

        fun FakeFirmware.focusSwitches(): Int = commandFrames.count { it[0].toInt() == BleCommandId.SET_FOCUS_ROCKET_BS }

        fun subject(id: Int): RocketSubject = fleet.scopedRockets().single { it.key?.rocketId == id }

        fun show(id: Int) {
            fleet.show(subject(id))
            test.runCurrent()
        }

        fun now(): Long = test.currentTime

        fun settle() = test.runCurrent()

        val shown: Int? get() = fleet.shownRocket()?.key?.rocketId
        val active: String? get() = fleet.activeDeviceId.value
        val followed: Int? get() = fleet.devices.value.getValue("BASE").session.focusRocketId.value
        val displayed: List<Int?>
            get() = FleetDashboard.displayed(
                fleet.scopedRockets(), fleet.hiddenRocketKeys.value, fleet.shownRocket(),
            ).map { it.key?.rocketId }
    }

    private fun bench(body: suspend Bench.() -> Unit) = runTest { Bench(this).body() }

    // ── A tap switches everything ────────────────────────────────────────

    @Test
    fun aTapMovesTheRadioAndWhatFollowsIt() = bench {
        val bs = station()
        bs.hears(1, "Booster")
        bs.hears(2, "Dart", "LANDED")
        assertEquals(1, shown)
        val before = bs.focusSwitches()
        assertEquals(RowTap.SELECT, fleet.tapOn(subject(2)))
        show(2)
        assertEquals(2, shown)
        assertEquals(2, followed)
        val session = fleet.devices.value.getValue("BASE").session
        assertEquals("LANDED", session.telemetry.value.state, "the cards are Dart's at once")
        assertEquals(before + 1, bs.focusSwitches(), "the base station is told")
        show(2)
        assertEquals(before + 1, bs.focusSwitches(), "nothing to switch")
    }

    @Test
    fun aBoardThatConnects_doesNotTakeTheScreen() = bench {
        val bs = station()
        bs.hears(1, "Booster")
        board(2, "Dart")
        assertEquals(1, shown)
        show(2)
        assertEquals("BOARD2", active)
        assertEquals(2, shown)
        assertEquals(1, followed, "the base station does not hear Dart")
        show(1)
        assertEquals("BASE", active)
        assertEquals(1, shown)
    }

    /** Of a rocket on its own link that the base station hears too, both. */
    @Test
    fun aRocketOnItsOwnLink_takesTheRadioWithIt() = bench {
        val bs = station()
        bs.hears(1, "Booster")
        bs.hears(2, "Dart")
        board(2, "Dart")
        show(2)
        assertEquals("BOARD2", active)
        assertEquals("BOARD2", fleet.shownRocket()?.direct?.deviceId)
        assertEquals(2, followed)
    }

    /** It asks first only where the radio would let go of a rocket in the air. */
    @Test
    fun aTapAsks_whileTheFollowedOneFliesAndTheRadioFollowsOne() {
        val cases = listOf(
            Triple(8, true, RowTap.SELECT), Triple(9, true, RowTap.CONFIRM), Triple(null, true, RowTap.CONFIRM),
            Triple(9, false, RowTap.SELECT),
        )
        for ((sf, flying, expected) in cases) bench {
            val bs = station(sf)
            bs.hears(1, "Booster", if (flying) "INFLIGHT" else "READY", if (flying) 1 else 0)
            bs.hears(2, "Dart")
            assertEquals(expected, fleet.tapOn(subject(2)), "SF$sf, flying $flying")
            assertEquals(RowTap.SELECT, fleet.tapOn(subject(1)), "it is followed already")
        }
    }

    // ── Hidden rows ──────────────────────────────────────────────────────

    @Test
    fun theRocketOnScreen_isNeverHidden() = bench {
        val bs = station()
        bs.hears(1, "Booster")
        bs.hears(2, "Dart")
        for (id in 1..2) fleet.hideRocket(RocketKey(5, id))
        assertEquals(listOf<Int?>(1), displayed)
        show(2)
        assertEquals(listOf<Int?>(2), displayed)
        assertFalse(RocketKey(5, 2) in fleet.hiddenRocketKeys.value)
    }

    // ── A rocket flies out of Bluetooth range ────────────────────────────

    @Test
    fun theBaseStation_takesOverTheRocketWhoseLinkDrops() = bench {
        val bs = station(sf = 9)
        bs.hears(1, "Booster")
        val dart = board(2, "Dart")
        bs.hears(2, "Dart")
        // On screen by its own link, while the radio follows the other one.
        fleet.setActiveDevice("BOARD2")
        assertEquals(2, shown)
        dart.fireDisconnect()
        settle()
        assertEquals("BASE", active)
        assertEquals(2, followed)
        assertEquals(2, shown, "the same rocket, now over LoRa")
    }

    /** Not when the radio would let go of another one in the air. */
    @Test
    fun theBaseStation_keepsARocketInTheAir() = bench {
        val bs = station(sf = 9)
        bs.hears(1, "Booster", "INFLIGHT", flags = 1)
        val dart = board(2, "Dart")
        bs.hears(2, "Dart")
        fleet.setActiveDevice("BOARD2")
        dart.fireDisconnect()
        settle()
        assertEquals(1, followed)
        assertEquals(1, shown)
    }

    /** The link of a board that is not on screen changes nothing. */
    @Test
    fun anotherBoardsDrop_leavesTheScreenAlone() = bench {
        val bs = station()
        bs.hears(1, "Booster")
        val dart = board(2, "Dart")
        bs.hears(2, "Dart")
        assertEquals(1, shown)
        dart.fireDisconnect()
        settle()
        assertEquals(1, shown)
        assertEquals(1, followed)
    }

    /**
     * Before the phone walks away from a rocket on its own link: the base
     * station's line says whether the radio will carry it.
     */
    @Test
    fun whetherTheBaseStationHearsTheRocketOnItsOwnLink() = bench {
        val bs = station()
        val dart = board(2, "Dart")
        dart.emitTelemetryJson("""{"st":"READY","fs":16}""")
        settle()
        fun says(id: Int = 2, afterMs: Long = 0) =
            subject(id).heardSlot(fleet.devices.value.getValue("BASE"), now() + afterMs)
        val not = PinnedRow.Slot("Not Connected", StatusLevel.CAUTION)
        assertEquals(not, says())
        bs.hears(1, "Booster")
        assertEquals(not, says(), "it hears another one")
        assertNull(says(id = 1), "its row is the base station's already")
        bs.hears(2, "Dart")
        assertEquals(PinnedRow.Slot("Connected", StatusLevel.OK), says())
        assertEquals(PinnedRow.Slot("Last Heard 20 s Ago", StatusLevel.CAUTION), says(afterMs = 20_500))
        assertEquals(PinnedRow.Slot("Last Heard 2 min Ago", StatusLevel.CAUTION), says(afterMs = 130_000))
        fun frame(afterMs: Long) = subject(2).radioFrame(fleet.devices.value.getValue("BASE"), now() + afterMs)
        assertNotNull(frame(0))
        assertNull(frame(20_500), "old")
        // Off, it sends no telemetry.
        dart.emitTelemetryJson("""{"st":"INITIALIZATION","fs":0}""")
        settle()
        assertNull(says(afterMs = 20_000))
    }

    /**
     * `T05-S7`: the base station's own readings go into the line of a rocket
     * lost on a chosen channel; the rule itself is in the shared cases.
     */
    @Test
    fun aRocketLostOnAChosenChannel_hasALine() = bench {
        val bs = station()
        val session = fleet.devices.value.getValue("BASE").session
        fun fixed(mhz: Double, hopOff: Boolean = true) {
            bs.emitTelemetryJson("""{"type":"config","lf":$mhz,"lsf":8,"lbw":250,"lcr":5,"lhd":$hopOff}""")
            bs.emitTelemetryJson("""{"type":"config_region","lrg":1}""")
            settle()
        }
        fun line(): String? = session.lostOnChannelLine(2, now())
        fixed(911.5)
        assertNull(line(), "it never heard this one")
        bs.hears(1, "Booster")
        bs.hears(2, "Dart")
        test.advanceTimeBy(30_000)
        bs.hears(1, "Booster")
        assertNull(line(), "not lost yet")
        test.advanceTimeBy(60_000)
        bs.hears(1, "Booster")
        assertEquals(true, line()?.contains("922.5 MHz"), "${line()}")
        bs.hears(1, "Booster", "INFLIGHT")
        assertNull(line(), "the other one flies")
        bs.hears(1, "Booster")
        assertNotNull(line())
        fixed(922.5)
        assertNull(line(), "it listens where a restarted rocket waits")
        fixed(911.5, hopOff = false)
        assertNull(line(), "it changes channels by itself")
    }

    /**
     * The LoRa dot, the base station's line and the LoRa bar never contradict
     * each other: the dot is green exactly while the line says "Connected" and
     * the bar has a frame.
     */
    @Test
    fun theLoraDot_agreesWithTheLineAndTheBar() = bench {
        val bs = station()
        val dart = board(2, "Dart")
        dart.emitTelemetryJson("""{"st":"READY","fs":16}""")
        settle()
        fun dot(id: Int = 2, afterMs: Long = 0): LoraDot {
            val base = fleet.devices.value.getValue("BASE")
            val rocket = subject(id)
            val dot = rocket.loraDot(base, now() + afterMs)
            assertEquals(rocket.radioFrame(base, now() + afterMs) != null, dot == LoraDot.Hears, "$dot")
            rocket.heardSlot(base, now() + afterMs)?.let {
                assertEquals(it.level == StatusLevel.OK, dot == LoraDot.Hears, "${it.text}, $dot")
            }
            return dot
        }
        fun lastHeardSec(dot: LoraDot) = (dot as? LoraDot.LastHeard)?.let { it.agoMs / 1000 }

        assertEquals(LoraDot.NeverHeard, dot())
        bs.hears(1, "Booster")
        assertEquals(LoraDot.NeverHeard, dot(), "it hears another one")
        // On the radio alone, where the line has nothing to say.
        assertEquals(LoraDot.Hears, dot(id = 1))
        assertEquals(20, lastHeardSec(dot(id = 1, afterMs = 20_500)))

        bs.hears(2, "Dart")
        assertEquals(LoraDot.Hears, dot())
        assertEquals(LoraDot.Hears, dot(afterMs = 2000))
        assertEquals(20, lastHeardSec(dot(afterMs = 20_500)))

        // Switched off, it is not heard any more: a few seconds later for all three.
        dart.emitTelemetryJson("""{"type":"config","ltxd":true}""")
        settle()
        assertEquals(LoraDot.Hears, dot())
        assertEquals(LoraDot.SwitchedOff, dot(afterMs = 4000))
        dart.emitTelemetryJson("""{"type":"config","ltxd":false}""")
        settle()
        assertEquals(4, lastHeardSec(dot(afterMs = 4000)))
        // With no region it sends nothing (T10-S6).  One that says nothing of
        // regions has a radio that is on.
        dart.emitTelemetryJson("""{"type":"config_region","lrg":0}""")
        settle()
        assertEquals(LoraDot.Hears, dot())
        assertEquals(LoraDot.NoRegion, dot(afterMs = 4000))
        dart.emitTelemetryJson("""{"type":"config_region","lrg":1}""")
        settle()
        assertEquals(4, lastHeardSec(dot(afterMs = 4000)))

        // While it looks for noise it hears none, and nobody can say.
        bs.emitTelemetryJson("""{"st":"READY","bscn":12}""")
        settle()
        assertEquals(LoraDot.Scanning, dot(afterMs = 20_000))
        bs.emitTelemetryJson("""{"st":"READY"}""")
        settle()
        assertEquals(20, lastHeardSec(dot(afterMs = 20_000)))

        // Off, it sends no telemetry.
        dart.emitTelemetryJson("""{"st":"INITIALIZATION","fs":0}""")
        settle()
        assertEquals(LoraDot.FlightComputerOff, dot(afterMs = 20_000))
    }

    /**
     * The bar's files are the rocket's on screen.  The settings are one page for
     * it and the base station, and open while either is connected.
     */
    @Test
    fun theBar_isTheRocketsOnScreen() = bench {
        assertNull(fleet.settingsDevice(), "nothing is connected")
        val bs = station()
        assertEquals("BASE", fleet.barDevice()?.deviceId, "no rocket is on screen")
        assertEquals("BASE", fleet.settingsDevice()?.deviceId)
        bs.hears(1, "Booster")
        assertEquals(1, shown)
        assertNull(fleet.barDevice(), "only on the radio")
        assertEquals("BASE", fleet.settingsDevice()?.deviceId)
        board(2, "Dart")
        show(2)
        assertEquals("BOARD2", fleet.barDevice()?.deviceId)
        assertEquals("BOARD2", fleet.settingsDevice()?.deviceId)
        show(1)
        assertNull(fleet.barDevice())
        assertEquals("BASE", fleet.settingsDevice()?.deviceId)
    }

    @Test
    fun theRadioOnlyQuestion() {
        val files = RadioOnlyPrompt("Atlas")
        assertEquals("Connect to Atlas?", files.title)
        assertEquals(
            "The app only has Atlas over the radio. Its flights open once its board is connected by Bluetooth.",
            files.message,
        )
        assertEquals("Base Station Logs", RadioOnlyPrompt.BASE_STATION)
    }

    @Test
    fun theQuestion_namesEachBoard() {
        val one = DisconnectPrompt(listOf("Beetle"))
        assertEquals(listOf("Disconnect Beetle?", "Disconnect"), listOf(one.title) + one.buttons)
        assertNull(one.all)
        val two = DisconnectPrompt(listOf("Beetle", "Field Base"))
        assertEquals(listOf("Disconnect?", "Disconnect Beetle", "Disconnect Field Base"), listOf(two.title) + two.buttons)
        assertEquals("Disconnect all", two.all)
    }

    // ── What a row is made from ──────────────────────────────────────────

    /**
     * An out computer that goes on sending while its flight computer is silent
     * has old data on a live link (#831).
     */
    @Test
    fun valuesAreAsOldAsTheBoardSays() = bench {
        val dart = board(2, "Dart")
        dart.emitTelemetryJson("""{"st":"READY","fs":16}""")
        settle()
        assertEquals(RocketFreshness.Live, subject(2).shownFreshness(now()))
        dart.emitTelemetryJson("""{"st":"READY","fs":16,"ds":1,"age":5000}""")
        settle()
        assertEquals(RocketFreshness.Stale(5_000), subject(2).shownFreshness(now()))
    }

    private fun profiles() = RocketProfileStore(folder, MemProfileStorage())

    @Test
    fun whetherTheBoardHasThePyroSettings() {
        val store = profiles()
        val atlas = store.addRocket("Atlas").id
        var frame = TelemetryData()
        store.moveBoard("BOARD1", atlas)
        assertEquals(PadVerdict.PyroSettings.ON_BOARD, store.pyroSettings("BOARD1", frame, null), "nobody has set them")
        store.edit(atlas) { it.copy(pyro1Enabled = true, pyro1TriggerMode = 0, pyro1TriggerValue = 2f) }
        assertTrue(ConfigGroup.PYRO in store.owedTo("BOARD1"))
        val sending = SyncState.Sending(setOf(ConfigGroup.PYRO))
        assertEquals(PadVerdict.PyroSettings.NOT_SENT, store.pyroSettings("BOARD1", frame, null), "a base station can send it none")
        assertEquals(PadVerdict.PyroSettings.SENDING, store.pyroSettings("BOARD1", frame, sending))
        assertEquals(PadVerdict.PyroSettings.NOT_SENT, store.pyroSettings("BOARD1", frame, SyncState.Failed("")))
        // What the rocket would refuse is not on its way.
        store.edit(atlas) { it.copy(pyro1TriggerValue = 200f) }
        assertEquals(PadVerdict.PyroSettings.NOT_SENT, store.pyroSettings("BOARD1", frame, sending))
        assertEquals(PadVerdict.PyroSettings.ON_BOARD, store.pyroSettings("BOARD9", frame, null), "a board in no rocket")
        // A rocket that flies without charges misses nothing.
        store.edit(atlas) { it.copy(pyro1Enabled = false) }
        assertTrue(ConfigGroup.PYRO in store.owedTo("BOARD1"))
        assertEquals(PadVerdict.PyroSettings.ON_BOARD, store.pyroSettings("BOARD1", frame, null))
        assertEquals(PadVerdict.PyroSettings.ON_BOARD, store.pyroSettings("BOARD1", frame, sending))
        // The board still has channel 2 enabled, and would fire it.
        frame = TelemetryData(sensorHealth = 1 shl 14)
        assertEquals(PadVerdict.PyroSettings.NOT_SENT, store.pyroSettings("BOARD1", frame, null))
        assertEquals(PadVerdict.PyroSettings.SENDING, store.pyroSettings("BOARD1", frame, sending))
    }

    /**
     * What no frame says: two boards on one Board ID, of a rocket on the
     * radio, and a firmware update left unfinished, of one on its own link.
     */
    @Test
    fun theVerdict_hasWhatThePhoneKnowsOfTheBoard() = bench {
        val store = profiles()
        val syncer = ActiveRocketSyncer(test.backgroundScope)
        fun reasons() = NamedRow.of(
            fleet.scopedRockets(), through = fleet.foregroundStation(), known = known.devices.value, store = store,
            syncer = syncer, fixes = emptyMap(), phone = null, nowMs = now(),
        ).first().row.verdict.reasons.map { it.short }
        val frame = """"st":"PRELAUNCH","fs":16,"vol":8.1,"nsat":12,"h":${0x100555}"""
        val bs = station()
        syncer.settingsHold = { true }
        bs.emitTelemetryJson("""{"rid":1,"run":"Main",$frame}""")
        settle()
        assertEquals(emptyList(), reasons())
        bs.emitTelemetryJson("""{"rid":1,"run":"Main","dup":1,$frame}""")
        settle()
        assertEquals(listOf("two boards, one ID"), reasons())
        board(1, "Main").emitTelemetryJson("{$frame}")
        settle()
        assertEquals(listOf("update not finished"), reasons())
        syncer.settingsHold = { false }
        assertEquals(emptyList(), reasons())
    }

    /** Two boards in one rocket: the row with one name to show has the board's. */
    @Test
    fun twoRowsOfOneRocket_areToldApartByTheirBoards() = bench {
        val store = profiles()
        val atlas = store.addRocket("Atlas").id
        for (unit in listOf("BOARD1", "BOARD2")) store.moveBoard(unit, atlas)
        fun names() = NamedRow.of(
            fleet.scopedRockets(), through = null, known = known.devices.value, store = store, syncer = null,
            fixes = emptyMap(), phone = null, nowMs = now(),
        ).map { it.shortName }
        board(1, "Main")
        assertEquals(listOf("Atlas"), names())
        board(2, "Backup")
        assertEquals(listOf("Main", "Backup"), names())
        assertNull(fleet.foregroundStation())
    }

    /**
     * Heard over the radio it has to be found; on its own link it is in hand,
     * where a charge that did not fire comes first.
     */
    @Test
    fun aLandedRow_saysHowFarOnlyOverTheRadio() = bench {
        val fixes = mapOf(RocketKey(5, 1) to LastValidRocketFix(1, 33.1, -118.0, numSats = 9, fixEpochMillis = 0))
        fun headline() = NamedRow.of(
            fleet.scopedRockets(), through = fleet.foregroundStation(), known = known.devices.value, store = profiles(),
            syncer = null, fixes = fixes, phone = 33.0 to -118.0, nowMs = now(),
        ).first().row.headline
        station().hears(1, "Main", "LANDED", flags = 255)
        val far = headline() as PinnedRow.Headline.Recovery
        assertEquals(11_120.0, far.away.distanceM, 100.0)
        board(1, "Main").emitTelemetryJson("""{"st":"LANDED","fs":255,"h":1}""")
        settle()
        assertFalse(headline() is PinnedRow.Headline.Recovery)
    }
}
