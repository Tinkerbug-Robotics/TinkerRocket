package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.EspImage
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import org.junit.jupiter.api.io.TempDir
import java.io.File
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * A whole-rocket update against a simulated rocket: two computers, the flight
 * computer's rail, the out computer's restart dropping the link and the rail,
 * and the flight computer's restart behind the relay. The production windows
 * run in virtual time, as OtaSessionTest's do. iOS twin:
 * RocketUpdateSessionFlowTests.swift, case for case.
 */
class RocketUpdateSessionTest {

    // ── The simulated rocket ─────────────────────────────────────────────

    /** Hands every command frame to the rocket once FakeFirmware has recorded it. */
    private class RocketLink(
        val fw: FakeFirmware,
        val onCommand: (ByteArray) -> Unit,
    ) : BleTransport by fw {
        override suspend fun write(char: TrCharacteristic, bytes: ByteArray, withResponse: Boolean) {
            fw.write(char, bytes, withResponse)
            if (char == TrCharacteristic.COMMAND && bytes.isNotEmpty()) onCommand(bytes)
        }
    }

    /**
     * What the rocket is, across links. A link is one BLE connection to its
     * out computer ([session]); the out computer's restart ends it, and a new
     * one comes.
     */
    private class FakeRocket(
        private val scope: CoroutineScope,
        private val clock: () -> Long,
        oc: String,
        fc: String,
        rail: Boolean = true,
        fcSilent: Boolean = false,
        /** The pyro settings its flight computer holds, as it reports them; null: firmware that names no source. */
        private val pyro: String? = null,
    ) {
        private val leftOpen = LeftOpenSettings()
        var ocInstalled = oc
        var fcInstalled = fc
        var rail = rail
        /** The flight computer is through setup_fc() and serving the relay. */
        var fcRunning = rail
        /**
         * The out computer has the flight computer's version. False after its
         * own restart until the flight computer reports in ("unknown").
         */
        var fcKnown = true
        /** A flight computer image that will not keep (rolls back on restart). */
        var fcRejectsImages = false
        /** The flight computer never comes up, whatever the rail does. */
        var fcDead = false
        /**
         * The flight computer's running image never reports its version: a
         * bench image with a built-in replay flight built before #2095.  The
         * image it gets next does.  A constructor argument, so the first
         * connect already says "unknown".
         */
        var fcSilent = fcSilent
        /** This many cmd 8 frames are lost on the way (#159). */
        var dropPowerCommands = 0

        /**
         * Phase 3: the firmware says whether each image has confirmed itself.
         * Off, neither says (older firmware) and the run waits fixed times.
         */
        var reportsConfirmation = false
        var ocConfirmed = true
        var fcConfirmed = true
        /** How long a new image takes to confirm itself. */
        var ocConfirmDelayMs = 1_000L
        var fcConfirmDelayMs = 4_000L
        var ocNeverConfirms = false
        var fcNeverConfirms = false
        /** "oc confirmed", "fc confirmed" and "finished", in the order they happened. */
        val events = mutableListOf<String>()

        /** Every cmd 8 the app sent, lost ones included. */
        val powerCommands = mutableListOf<Boolean>()
        /** The number of every command the app sent, on any link. */
        val commands = mutableListOf<Int>()
        /** Which computer each transfer went to, in order. */
        val flashed = mutableListOf<RocketComputer>()

        var session: DeviceSession? = null
            private set
        private var fw: FakeFirmware? = null
        private var ticker: Job? = null
        private var toFc = false
        private var chunksAtBegin = 0

        init {
            connect()
        }

        private fun fcReported() = if (fcKnown && !fcSilent) fcInstalled else "unknown"
        private fun fcIdentity(): String {
            val flags = when {
                !reportsConfirmation -> ""
                !fcKnown || fcSilent -> ""","oc_ok":${if (ocConfirmed) 1 else 0}"""
                else -> ""","oc_ok":${if (ocConfirmed) 1 else 0},"fc_ok":${if (fcConfirmed) 1 else 0}"""
            }
            return """{"type":"fc_identity","fc_fw":"${fcReported()}"$flags}"""
        }

        private fun connect() {
            val f = FakeFirmware(scope).apply {
                configIdentityJson =
                    """{"type":"config_identity","uid":"u1","un":"Atlas","nid":5,"rid":1,"dt":"R","fw":"$ocInstalled"}"""
                fcIdentityJson = fcIdentity()
                // Until the flight computer runs, the out computer has its own copy.
                if (pyro != null) {
                    configPyroJson = if (fcRunning) pyro else pyro.replace(""""src":"fc","fnv":true""", """"src":"oc"""")
                }
            }
            val s = DeviceSession(
                scope = scope,
                transport = RocketLink(f) { onCommand(it) },
                connectedDeviceName = "TR-R-Atlas",
                clock = clock,
                leftOpenSettings = leftOpen,
            )
            fw = f
            session = s
            s.start()
            // The out computer's telemetry, as it streams to a connected phone.
            ticker = scope.launch {
                while (true) {
                    delay(500)
                    emitTelemetry()
                }
            }
        }

        /** The user connects again, with the rocket switched on meanwhile. */
        fun reconnectWithPower() {
            dropLink()
            rail = true
            fcRunning = true
            connect()
        }

        private fun dropLink() {
            val s = session
            session = null
            ticker?.cancel()
            fw = null
            s?.close()
        }

        private fun emitTelemetry() {
            val json = when {
                !rail -> """{"st":"INITIALIZATION","fs":0}"""
                !fcRunning -> """{"st":"INITIALIZATION","fs":16,"bs":1}"""
                else -> """{"st":"READY","fs":16}"""
            }
            fw?.emitTelemetryJson(json)
        }

        /** The out computer relays the flight computer's identity. */
        private fun publishFc() {
            fw?.let {
                it.fcIdentityJson = fcIdentity()
                it.emitTelemetryJson(fcIdentity())
                if (pyro != null) {
                    it.configPyroJson = pyro
                    it.emitTelemetryJson(pyro)
                }
            }
        }

        private fun onCommand(frame: ByteArray) {
            val f = fw ?: return
            val payload = frame.copyOfRange(1, frame.size)
            commands += frame[0].toInt() and 0xFF
            when (frame[0].toInt() and 0xFF) {
                BleCommandId.OTA_BEGIN -> {
                    toFc = payload[0].toInt() != 0
                    chunksAtBegin = f.otaChunks.size
                    // The out computer refuses to relay to a flight computer
                    // that is off or still starting (#1161).
                    if (toFc && !(rail && fcRunning)) f.emitOtaStatus("verify_failed", err = "fc_not_ready")
                    else f.emitOtaStatus("ready")
                }
                BleCommandId.OTA_FINISH -> {
                    val bytes = f.otaChunks.drop(chunksAtBegin).fold(ByteArray(0)) { acc, c ->
                        acc + c.copyOfRange(Commands.OTA_CHUNK_HEADER_BYTES, c.size)
                    }
                    val version = EspImage.parse(bytes)?.version.orEmpty()
                    f.emitOtaStatus("ready_to_boot", bytes = bytes.size.toLong(), fw = version)
                    flashed += if (toFc) RocketComputer.FLIGHT_COMPUTER else RocketComputer.OUT_COMPUTER
                    if (toFc) rebootFlightComputer(version) else rebootOutComputer(version)
                }
                BleCommandId.POWER_TOGGLE -> {
                    val on = payload.firstOrNull()?.toInt() != 0
                    powerCommands += on
                    if (dropPowerCommands > 0) {
                        dropPowerCommands -= 1
                    } else if (on) {
                        powerOn()
                    } else {
                        powerOff()
                    }
                }
                else -> Unit
            }
        }

        private fun powerOn() {
            rail = true
            emitTelemetry()
            if (fcDead) return
            scope.launch {
                delay(5_000)   // a boot, shortened
                if (!rail) return@launch
                fcRunning = true
                fcKnown = true
                publishFc()
                emitTelemetry()
            }
        }

        /** The app hears of it with the next telemetry frame. */
        private fun powerOff() {
            rail = false
            fcRunning = false
        }

        /**
         * The out computer restarts into [version] once the app has read
         * ready_to_boot: the link drops, the rail with it, and a new link
         * comes once it is back.
         */
        private fun rebootOutComputer(version: String) {
            scope.launch {
                delay(500)
                dropLink()
                delay(3_000)
                ocInstalled = version
                rail = false
                fcRunning = false
                fcKnown = false
                ocConfirmed = false   // booted PENDING_VERIFY
                connect()
                if (ocNeverConfirms) return@launch
                delay(ocConfirmDelayMs)
                ocConfirmed = true
                publishFc()
                events += "oc confirmed"
            }
        }

        /** The flight computer restarts behind the relay into [version]. */
        private fun rebootFlightComputer(version: String) {
            fcRunning = false
            scope.launch {
                if (reportsConfirmation) {
                    // The out computer's "fc_ok":0 for ready_to_boot reaches
                    // the phone after the status does: until then the old
                    // image's "confirmed" is the latest word.
                    delay(200)
                    fcConfirmed = false
                    publishFc()
                    delay(2_800)
                } else {
                    delay(3_000)
                }
                if (!fcRejectsImages) {
                    fcInstalled = version
                    fcSilent = false
                }
                fcRunning = true
                publishFc()
                emitTelemetry()
                if (!reportsConfirmation || fcNeverConfirms) return@launch
                delay(fcConfirmDelayMs)
                fcConfirmed = true
                publishFc()
                events += "fc confirmed"
            }
        }
    }

    // ── Helpers ──────────────────────────────────────────────────────────

    private val oldOc = "aaaa1111-v10+20261201-0900"
    private val oldFc = "aaaa1111-v10+20261201-0901"
    private val newOc = "bbbb2222-v10+20261211-1000"
    private val newFc = "bbbb2222-v10+20261211-1001"
    private val newTarget = RocketUpdateTarget(ocVersion = newOc, fcVersion = newFc)
    private val oldTarget = RocketUpdateTarget(ocVersion = oldOc, fcVersion = oldFc)

    /** An image EspImage.parse reads [version] from (see OtaSessionTest). */
    private fun espImage(version: String, n: Int = 1200): ByteArray {
        val b = ByteArray(n) { (it % 251).toByte() }
        b[0] = 0xE9.toByte()
        b[32] = 0x32; b[33] = 0x54; b[34] = 0xCD.toByte(); b[35] = 0xAB.toByte()
        val v = version.toByteArray(Charsets.US_ASCII)
        for (i in v.indices) b[48 + i] = v[i]
        b[48 + v.size] = 0
        return b
    }

    /** A rocket on the link, its readback and first telemetry in. */
    private fun TestScope.rocket(
        oc: String,
        fc: String,
        rail: Boolean = true,
        fcSilent: Boolean = false,
        pyro: String? = null,
    ): FakeRocket {
        val r = FakeRocket(backgroundScope, { currentTime }, oc, fc, rail, fcSilent, pyro)
        runCurrent()
        advanceTimeBy(1_500)
        runCurrent()
        return r
    }

    private fun TestScope.make(rocket: FakeRocket, store: RocketUpdateStore): RocketUpdateSession {
        val ota = OtaSession(
            scope = backgroundScope,
            sessionLookup = { rocket.session },
            nanoTime = { currentTime * 1_000_000L },
        )
        return RocketUpdateSession(backgroundScope, ota, store) { rocket.session }
    }

    private fun TestScope.runUntil(what: String, maxMs: Long = 600_000, predicate: () -> Boolean) {
        var waited = 0L
        while (!predicate()) {
            if (waited >= maxMs) fail("timed out waiting for $what")
            advanceTimeBy(100)
            runCurrent()
            waited += 100
        }
    }

    private fun TestScope.runToTheEnd(session: RocketUpdateSession) =
        runUntil("the run ends") {
            val p = session.phase.value
            p is RocketUpdateSession.Phase.Done || p is RocketUpdateSession.Phase.Failed
        }

    // ── Runs ─────────────────────────────────────────────────────────────

    @Test
    fun upgrade_outComputerFirst_thenPowersTheFlightComputerOn_andFinishes() = runTest {
        val rocket = rocket(oldOc, oldFc)
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)
        val finished = mutableListOf<String>()
        session.onFinished = { finished += it }

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runCurrent()
        assertTrue(store.holdsSettings("u1", oldOc, oldFc), "held from the start")
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf(RocketComputer.OUT_COMPUTER, RocketComputer.FLIGHT_COMPUTER), rocket.flashed)
        assertEquals(newOc, rocket.ocInstalled)
        assertEquals(newFc, rocket.fcInstalled)
        // The out computer's restart turned the rail off; the run turned it on.
        assertEquals(true, rocket.powerCommands.firstOrNull())
        // It was on before, so it stays on.
        assertFalse(false in rocket.powerCommands)
        assertNull(store.record("u1"), "a finished run leaves no record")
        assertFalse(store.holdsSettings("u1", newOc, newFc))
        assertEquals(listOf("u1"), finished)
    }

    @Test
    fun downgrade_flightComputerFirst_andReadsItBackAfterTheOutComputer() = runTest {
        val rocket = rocket(newOc, newFc)
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(oldOc), espImage(oldFc), oldTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(oldTarget), session.phase.value)
        assertEquals(listOf(RocketComputer.FLIGHT_COMPUTER, RocketComputer.OUT_COMPUTER), rocket.flashed)
        // The out computer went last and its restart turned the flight
        // computer off: the run powered it on to read its version.
        assertEquals(listOf(true), rocket.powerCommands)
        assertTrue(rocket.fcKnown)
    }

    @Test
    fun railOffAtTheStart_isPutBackOffAtTheEnd() = runTest {
        val rocket = rocket(oldOc, oldFc, rail = false)
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)
        runCurrent()

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(false, rocket.powerCommands.lastOrNull())
        assertFalse(rocket.rail)
    }

    @Test
    fun sameBuildAgain_flashesBothAndFinishes() = runTest {
        val rocket = rocket(newOc, newFc)
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf(RocketComputer.OUT_COMPUTER, RocketComputer.FLIGHT_COMPUTER), rocket.flashed)
    }

    /**
     * What the hold kept back goes out right behind the power-off that ends
     * such a run.  The out computer acknowledges it, and its flight computer is
     * off before it gets any of it.  So nothing counts as delivered, and at the
     * next connect it is sent again, not replaced by what the board still has.
     */
    @Test
    fun railOffAtTheStart_whatTheBoardIsOwed_isStillOwedAtTheEnd(@TempDir folder: File) = runTest {
        val rocket = rocket(
            oldOc, oldFc, rail = false,
            pyro = """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":1.0,""" +
                """"p3e":false,"p3m":0,"p3v":1.0,"p4e":false,"p4m":0,"p4v":1.0,"src":"fc","fnv":true}""",
        )
        val updates = RocketUpdateStore(directory = null)
        val profiles = RocketProfileStore(folder, MemProfileStorage())
        val atlas = profiles.addRocket("Atlas").id
        profiles.edit(atlas) { it.copy(pidKp = 0.5f, imuRateHz = 960, pyro1Enabled = true, pyro1TriggerValue = 2.5f) }
        profiles.moveBoard("u1", atlas)
        val owed = setOf(ConfigGroup.PID, ConfigGroup.IMU_RATE, ConfigGroup.PYRO)
        fun values() = profiles.settingsOf(atlas)!!.let { Triple(it.pidKp, it.imuRateHz, it.pyroChannels) }
        val set = values()

        // As AppContainer wires them; the syncer follows the rocket's link.
        val syncer = ActiveRocketSyncer(backgroundScope)
        syncer.settingsHold = { s ->
            s.identity.value.let { updates.holdsSettings(it.unitId, it.firmwareVersion, it.fcFirmwareVersion) }
        }
        backgroundScope.launch {
            while (true) {
                rocket.session?.let { syncer.attach(it, profiles) } ?: syncer.detach()
                delay(100)
            }
        }
        val session = make(rocket, updates)
        session.onFinished = { syncer.refresh() }
        advanceTimeBy(1_000)
        assertEquals(ActiveRocketSyncer.SyncState.WaitingForPower(owed), syncer.syncState.value)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)
        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        val settings = listOf(BleCommandId.PID_CONFIG, BleCommandId.IMU_RATE, BleCommandId.PYRO_CONFIG)
        val end = rocket.commands.lastIndexOf(BleCommandId.POWER_TOGGLE)
        assertEquals(emptyList(), rocket.commands.take(end).filter { it in settings }, "held back")
        assertEquals(settings, rocket.commands.drop(end + 1).filter { it in settings }, "written behind the power-off")
        val written = rocket.session!!.settingsLink.value
        assertEquals(written.writes, written.acknowledged)

        advanceTimeBy(60_000)
        assertEquals(written.taken, rocket.session!!.settingsLink.value.taken)
        assertEquals(owed, profiles.owedTo("u1"))
        assertEquals(ActiveRocketSyncer.SyncState.WaitingForPower(owed), syncer.syncState.value)
        assertEquals(set, values())

        rocket.commands.clear()
        rocket.reconnectWithPower()
        advanceTimeBy(2_000)
        assertEquals(settings, rocket.commands.filter { it in settings }, "all of it again")
        assertEquals(owed, profiles.owedTo("u1"))
        assertEquals(set, values())
        assertEquals(emptySet(), syncer.exchange.value.read intersect owed)
    }

    // ── Confirmation reported (Phase 3) ──────────────────────────────────

    @Test
    fun confirmationReported_waitsForEachImage_pastTheFixedWaits() = runTest {
        val rocket = rocket(oldOc, oldFc)
        rocket.reportsConfirmation = true
        // Longer than the fixed 20 s wait, inside the 60 s limit.
        rocket.fcConfirmDelayMs = 36_000
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)
        session.onFinished = { rocket.events += "finished" }

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf("oc confirmed", "fc confirmed", "finished"), rocket.events)
    }

    @Test
    fun sameBuildAgain_waitsForTheNewImage_notTheOldOnesConfirmation() = runTest {
        // Verified before the flight computer restarts (#1337), while the
        // phone still holds the old image's "confirmed".
        val rocket = rocket(newOc, newFc)
        rocket.reportsConfirmation = true
        rocket.fcConfirmDelayMs = 36_000
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)
        session.onFinished = { rocket.events += "finished" }

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf("oc confirmed", "fc confirmed", "finished"), rocket.events)
    }

    @Test
    fun flightComputerNeverConfirms_failsAtItsLimit_andKeepsTheRun() = runTest {
        val rocket = rocket(oldOc, oldFc)
        rocket.reportsConfirmation = true
        rocket.fcNeverConfirms = true
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        val failed = assertIs<RocketUpdateSession.Phase.Failed>(session.phase.value)
        assertTrue(
            "flight computer runs the new firmware but did not confirm it within 60 s" in failed.reason,
            failed.reason,
        )
        assertTrue(
            failed.reason.endsWith("the new firmware does not work on this board: flash the previous pair."),
            failed.reason,
        )
        assertEquals(listOf(RocketComputer.OUT_COMPUTER, RocketComputer.FLIGHT_COMPUTER), rocket.flashed)
        assertNotNull(store.record("u1"), "the run stays on record")
    }

    @Test
    fun outComputerNeverConfirms_stopsBeforeTheFlightComputer() = runTest {
        val rocket = rocket(oldOc, oldFc)
        rocket.reportsConfirmation = true
        rocket.ocNeverConfirms = true
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        val failed = assertIs<RocketUpdateSession.Phase.Failed>(session.phase.value)
        assertTrue(
            "out computer runs the new firmware but did not confirm it within 30 s" in failed.reason,
            failed.reason,
        )
        assertEquals(listOf(RocketComputer.OUT_COMPUTER), rocket.flashed)
    }

    /** A cmd 8 lost on the way costs one retry window, not the run (#159). */
    @Test
    fun aLostPowerOnIsSentAgain() = runTest {
        val rocket = rocket(oldOc, oldFc)
        rocket.dropPowerCommands = 1
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf(true, true), rocket.powerCommands)
    }

    // ── Failures ─────────────────────────────────────────────────────────

    @Test
    fun flightComputerRollsBack_failsAndKeepsHolding() = runTest {
        val rocket = rocket(oldOc, oldFc)
        rocket.fcRejectsImages = true
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        val failed = assertIs<RocketUpdateSession.Phase.Failed>(session.phase.value)
        assertEquals(
            "The flight computer went back to $oldFc: it did not keep the new image. The board now runs a mix of " +
                "firmware; finish the update or flash the previous pair before flying.",
            failed.reason,
        )
        assertEquals(newTarget, store.record("u1")?.target, "the run stays on record")
        assertFalse("u1" in store.running.value)
        assertTrue(
            store.holdsSettings("u1", newOc, oldFc),
            "new out computer, old flight computer: still held",
        )
    }

    @Test
    fun flightComputerNeverStarts_failsAfterItsStartWindow() = runTest {
        val rocket = rocket(oldOc, oldFc)
        rocket.fcDead = true
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        val failed = assertIs<RocketUpdateSession.Phase.Failed>(session.phase.value)
        assertTrue(failed.reason.contains("did not start"), failed.reason)
        assertEquals(listOf(RocketComputer.OUT_COMPUTER), rocket.flashed)
        assertNotNull(store.record("u1"))
    }

    /**
     * Bench 2026-12-19: the flight computer ran an image that never reports
     * its version.  The out computer's step went fine, then the run waited the
     * whole 90 s for a version and said "did not start … Check the battery".
     * Up and taking updates is enough to send it the image.
     */
    @Test
    fun upgrade_aFlightComputerThatNeverReports_stillGetsItsImage() = runTest {
        val rocket = rocket(oldOc, oldFc, fcSilent = true)
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf(RocketComputer.OUT_COMPUTER, RocketComputer.FLIGHT_COMPUTER), rocket.flashed)
        assertEquals(newFc, rocket.fcInstalled)
        assertNull(store.record("u1"))
    }

    @Test
    fun cancel_stopsAndKeepsTheRunOnRecord() = runTest {
        val rocket = rocket(oldOc, oldFc)
        rocket.fcDead = true   // parks the run on "starting the flight computer"
        val store = RocketUpdateStore(directory = null)
        val session = make(rocket, store)

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runUntil("waiting for the flight computer") {
            session.phase.value == RocketUpdateSession.Phase.StartingFlightComputer
        }
        session.cancel()

        val failed = assertIs<RocketUpdateSession.Phase.Failed>(session.phase.value)
        assertEquals(
            "Cancelled. The board may now run a mix of old and new firmware: finish the update before flying.",
            failed.reason,
        )
        assertFalse("u1" in store.running.value)
        assertNotNull(store.record("u1"))
        // It stays cancelled: nothing later overwrites it.
        advanceTimeBy(100_000)
        runCurrent()
        assertIs<RocketUpdateSession.Phase.Failed>(session.phase.value)
        assertTrue((session.phase.value as RocketUpdateSession.Phase.Failed).reason.startsWith("Cancelled"))
    }

    @Test
    fun notConnected_saysSoAndRecordsNothing() = runTest {
        val store = RocketUpdateStore(directory = null)
        val ota = OtaSession(scope = backgroundScope, sessionLookup = { null })
        val session = RocketUpdateSession(backgroundScope, ota, store) { null }

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runCurrent()

        assertEquals(RocketUpdateSession.Phase.Failed("The board is not connected."), session.phase.value)
        assertTrue(store.records.value.isEmpty())
    }

    /** A run is recorded by the hardware ID, which comes a moment after the link. */
    @Test
    fun beforeTheHardwareIdIsKnown_saysSoAndRecordsNothing() = runTest {
        val fw = FakeFirmware(backgroundScope).apply { configIdentityJson = """{"type":"config_identity","dt":"R"}""" }
        val board = DeviceSession(backgroundScope, fw, connectedDeviceName = "TR-R-Atlas", clock = { currentTime })
        board.start()
        runCurrent()
        val store = RocketUpdateStore(directory = null)
        val ota = OtaSession(scope = backgroundScope, sessionLookup = { board })
        val session = RocketUpdateSession(backgroundScope, ota, store) { board }

        session.start(espImage(newOc), espImage(newFc), newTarget, RocketUpdatePlan.Mode.FULL)
        runCurrent()

        assertEquals(
            RocketUpdateSession.Phase.Failed("The board has not reported its hardware ID yet. Try again in a moment."),
            session.phase.value,
        )
        assertTrue(store.records.value.isEmpty())
    }

    // ── Finishing ────────────────────────────────────────────────────────

    @Test
    fun finish_afterTheOutComputerLanded_flashesOnlyTheFlightComputer() = runTest {
        // A run that stopped after its first step: new out computer, old
        // flight computer, rail off after the out computer's restart.
        val rocket = rocket(newOc, oldFc, rail = false)
        val store = RocketUpdateStore(directory = null)
        store.begin("u1", newTarget, espImage(newOc), espImage(newFc))
        val session = make(rocket, store)

        session.finish()
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf(RocketComputer.FLIGHT_COMPUTER), rocket.flashed)
        assertNull(store.record("u1"))
    }

    /**
     * The bench case itself: Finish update with the out computer done and the
     * flight computer up on an image that never reports.  It used to stall
     * the same 90 s on every try.
     */
    @Test
    fun finish_aFlightComputerThatNeverReports_getsItsImage() = runTest {
        val rocket = rocket(newOc, oldFc, fcSilent = true)
        assertEquals("unknown", rocket.session?.identity?.value?.fcFirmwareVersion)
        val store = RocketUpdateStore(directory = null)
        store.begin("u1", newTarget, espImage(newOc), espImage(newFc))
        val session = make(rocket, store)

        session.finish()
        runToTheEnd(session)

        assertEquals(RocketUpdateSession.Phase.Done(newTarget), session.phase.value)
        assertEquals(listOf(RocketComputer.FLIGHT_COMPUTER), rocket.flashed)
        assertNull(store.record("u1"))
        // No power-on: the rail was on and the flight computer up.
        assertTrue(rocket.powerCommands.isEmpty())
    }

    @Test
    fun finish_withNoRecord_saysSo() = runTest {
        val rocket = rocket(newOc, oldFc)
        val session = make(rocket, RocketUpdateStore(directory = null))
        session.finish()
        assertEquals(
            RocketUpdateSession.Phase.Failed("There is no unfinished update for this board on this phone."),
            session.phase.value,
        )
    }

    @Test
    fun discard_dropsTheRecord_liftsTheHold_andLetsTheSyncerSend() = runTest {
        val rocket = rocket(newOc, oldFc)
        val store = RocketUpdateStore(directory = null)
        store.begin("u1", newTarget, espImage(newOc), espImage(newFc))
        val session = make(rocket, store)
        val finished = mutableListOf<String>()
        session.onFinished = { finished.add(it) }
        assertTrue(store.holdsSettings("u1", newOc, oldFc))

        session.discard("u1")

        assertNull(store.record("u1"))
        assertFalse(store.holdsSettings("u1", newOc, oldFc))
        assertEquals(RocketUpdateSession.Phase.Idle, session.phase.value)
        assertEquals(listOf("u1"), finished)
        assertTrue(rocket.flashed.isEmpty(), "nothing is flashed")
    }

    // ── The store on disk ────────────────────────────────────────────────

    @Test
    fun store_keepsARunAcrossARestartOfTheApp_andRefusesDamagedImages() {
        val dir = File.createTempFile("RocketUpdateStoreTest", "").let { f ->
            f.delete()
            File(f.path).apply { mkdirs() }
        }
        try {
            val a = RocketUpdateStore(dir)
            assertTrue(a.begin("u1", newTarget, espImage(newOc), espImage(newFc)))

            val b = RocketUpdateStore(dir)
            assertEquals(newTarget, b.record("u1")?.target)
            assertContentEquals(espImage(newOc), b.images("u1")?.oc)
            assertTrue(b.holdsSettings("u1", newOc, oldFc))

            File(dir, "u1/fc.bin").writeBytes(byteArrayOf(0))
            assertNull(b.images("u1"), "a damaged image is never handed back")

            b.clear("u1")
            assertNull(RocketUpdateStore(dir).record("u1"))
        } finally {
            dir.deleteRecursively()
        }
    }

    @Test
    fun store_recordIsTheIosShape() {
        val rec = RocketUpdateStore.Record(
            unitId = "u1", target = newTarget, ocSha256 = "aa", fcSha256 = "bb",
            startedAtMs = 978_307_200_000L + 1_500L,
        )
        val json = RocketUpdateStore.RecordCodec.encode(rec)
        assertTrue(json.contains("\"unitID\":\"u1\""), json)
        assertTrue(json.contains("\"target\":{\"ocVersion\":\"$newOc\",\"fcVersion\":\"$newFc\"}"), json)
        assertTrue(json.contains("\"startedAt\":1.5"), json)
        assertEquals(rec, RocketUpdateStore.RecordCodec.decode(json))
    }
}
