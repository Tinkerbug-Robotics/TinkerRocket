package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import java.io.File
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNull
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.emptyFlow
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import org.junit.jupiter.api.io.TempDir

/**
 * What reaches the voice and the pop-up from boards that are connected, through
 * the fleet: the rules themselves are VoiceAlertCasesTest's.  iOS twin:
 * FleetAlertsTests.swift.
 */
class FleetAlertsTest {

    @TempDir
    lateinit var folder: File

    private class Voice : TelemetryAnnouncer {
        val said = mutableListOf<String>()
        override var landingCalled = false
        override fun processTelemetry(telemetry: TelemetryData) = Unit
        override fun reset() = Unit
        override fun followStream(baseline: TelemetryData?) = Unit
        override fun say(text: String) { said += text }
        override fun sayNow(text: String) { said += "now: $text" }
    }

    private inner class Bench(val test: TestScope) {
        private val known = KnownDeviceStore(InMemoryKnownStorage())
        private val store = RocketProfileStore(folder, MemProfileStorage())
        private val boards = mutableMapOf<String, FakeFirmware>()
        val voice = Voice()
        val said get() = voice.said
        val fleet: FleetManager<DeviceSession>
        val alerts: FleetAlerts

        init {
            lateinit var made: FleetManager<DeviceSession>
            lateinit var watch: FleetAlerts
            made = FleetManager(
                scope = test.backgroundScope,
                scanner = object : BleScanner {
                    override fun advertisements(): Flow<BleAdvertisement> = emptyFlow()
                },
                transportFactory = object : TransportFactory {
                    override fun create(deviceId: String, autoConnect: Boolean): BleTransport = boards.getValue(deviceId)
                },
                sessionFactory = object : FleetSessionFactory<DeviceSession> {
                    override fun create(
                        deviceId: String, advertisedName: String, generation: Int, transport: BleTransport,
                        initialDeviceType: BleDeviceType, seedFocusRocket: Int?,
                    ) = DeviceSession(
                        scope = test.backgroundScope, transport = transport, connectedDeviceName = advertisedName,
                        initialDeviceType = initialDeviceType, clock = { test.currentTime }, knownDevices = known,
                        onAutoFocus = { rid -> made.noteAutoFocus(deviceId, rid) },
                        onUserFocus = { rid -> made.recordFocus(deviceId, rid) },
                        onIdentity = { msg, pusher -> made.onIdentityReadback(deviceId, msg, pusher) },
                        onRocketFix = { t, key -> made.noteRocketFrame(t, key).also { watch.noteFrame(t, key) } },
                        fixLookup = made::lastValidRocketFix, hiddenRockets = { made.hiddenRocketKeys.value },
                    ).also { session -> seedFocusRocket?.let(session::seedFocusRocket); session.start() }

                    override fun close(session: DeviceSession) = session.close()
                    override fun drop(session: DeviceSession, nowMs: Long) = session.drop(nowMs)
                    override fun isPoweringOff(session: DeviceSession) = session.isPoweringOff
                    override fun comesBackFromPowerOff(session: DeviceSession) = session.comesBackFromPowerOff
                    override fun awaitPowerOff(session: DeviceSession) = session.awaitPowerOff()
                },
                knownDevices = known,
                nowMillis = { test.currentTime },
                takeOver = FleetManager<DeviceSession>::baseStationTakingOver,
                onScreen = FleetManager<DeviceSession>::pageDeviceId,
                hasRow = FleetManager<DeviceSession>::hasLostRow,
            )
            watch = FleetAlerts({ made }, { voice }, { made.dashboardRows(store, null, it) }, { test.currentTime })
            fleet = made
            alerts = watch
        }

        fun after(ms: Long) {
            test.advanceTimeBy(ms)
            test.runCurrent()
        }

        private fun join(id: String, identity: String, config: String? = null): FakeFirmware {
            val fw = boards.getOrPut(id) {
                FakeFirmware(test.backgroundScope).apply {
                    configJson = config
                    configPyroJson = null
                    configIdentityJson = """{"type":"config_identity","uid":"$id",$identity}"""
                    pushEchoWithConfig = false
                }
            }
            fleet.connect(id)
            after(1100)
            fleet.voiceDevice()?.session?.telemetryAnnouncer = voice
            return fw
        }

        fun station() = join("BASE", """"un":"Base","dt":"B","nid":5""", """{"type":"config","lsf":8,"lbw":250,"lcr":5}""")
        fun board(id: Int) = join("BOARD$id", """"un":"Board $id","dt":"R","nid":5,"rid":$id""")

        fun drop(id: String) {
            boards.getValue(id).fireDisconnect(reason = 8)
            test.runCurrent()
        }

        fun FakeFirmware.hears(
            id: Int, state: String = "PRELAUNCH", health: Int = GOOD, height: Int = 0, rate: Int = 0, resent: Boolean = false,
        ) {
            val age = if (resent) 1 else 0
            emitTelemetryJson(
                """{"rid":$id,"run":"Board $id","st":"$state","fs":16,"vol":8.1,"nsat":12,"h":$health,"ds":$age,""" +
                    """ "palt":$height,"arate":$rate}""",
            )
            test.runCurrent()
        }

        /** One frame of each a second, for that long. */
        fun forSeconds(n: Int, frame: () -> Unit) = repeat(n) { after(1000); frame() }

        /** No frame at all, for that long: the look once a second. */
        fun quiet(n: Int) = forSeconds(n) { alerts.look() }
    }

    private fun bench(body: Bench.() -> Unit) = runTest { Bench(this).body() }

    // ── On the pad ───────────────────────────────────────────────────────

    @Test
    fun aRocketThatTurnsRedOnThePad_isCalledOutOnce() = bench {
        val bs = station()
        forSeconds(5) { bs.hears(1) }
        assertEquals(emptyList(), said, "ready to fly is on the screen only")
        forSeconds(20) { bs.hears(1, health = NO_IMU) }
        assertEquals(listOf("Do not fly. IMU failed."), said)
        forSeconds(20) { bs.hears(1) }
        assertEquals(1, said.size, "and so is that it came good again")
    }

    @Test
    fun ofTwoRockets_itSaysWhich() = bench {
        val bs = station()
        forSeconds(5) { bs.hears(1); bs.hears(2) }
        forSeconds(10) { bs.hears(1); bs.hears(2, health = NO_IMU) }
        assertEquals(listOf("Board 2. Do not fly. IMU failed."), said)
        assertEquals(VoiceRocket("Board 1", several = true), alerts.voiceRocket())
    }

    @Test
    fun aRocketTakenOffTheDashboard_saysNothing() = bench {
        val bs = station()
        forSeconds(5) { bs.hears(1); bs.hears(2) }
        fleet.hideRocket(RocketKey(5, 2))
        forSeconds(20) { bs.hears(1); bs.hears(2, health = NO_IMU, height = 200, rate = 90) }
        assertEquals(emptyList(), said)
        assertEquals(VoiceRocket("Board 1", several = false), alerts.voiceRocket())
        assertNull(alerts.notice.value)
    }

    // ── Links ────────────────────────────────────────────────────────────

    @Test
    fun theRadioLink_isCalledOut() = bench {
        val bs = station()
        forSeconds(3) { bs.hears(1) }
        // The base station goes on re-sending the last frame it has.
        forSeconds(59) { bs.hears(1, resent = true) }
        assertEquals(emptyList(), said)
        forSeconds(2) { bs.hears(1, resent = true) }
        assertEquals(listOf("Rocket link lost"), said)
        forSeconds(3) { bs.hears(1) }
        assertEquals(listOf("Rocket link lost", "Rocket link back"), said)
    }

    @Test
    fun aRocketTheBaseStationHasNotHeardInThisRun_isNotLost() = bench {
        val bs = station()
        forSeconds(90) { bs.hears(1, resent = true) }
        assertEquals(emptyList(), said)
    }

    @Test
    fun inFlight_fiveSecondsAreALostLink_unlessItsLandingWasCalled() = bench {
        val bs = station()
        forSeconds(3) { bs.hears(1, "INFLIGHT", height = 300, rate = -20) }
        quiet(4)
        assertEquals(emptyList(), said)
        quiet(2)
        assertEquals(listOf("Rocket link lost"), said)

        forSeconds(65) { bs.hears(1, "INFLIGHT", height = 40, rate = -5) }
        said.clear()
        voice.landingCalled = true
        quiet(100)
        assertEquals(emptyList(), said, "it is down, and out of range")
    }

    /** Owner, 2026-12-29: a Bluetooth link is never called out. */
    @Test
    fun aBluetoothLink_isNeverCalledOut() = bench {
        val bs = station()
        val own = board(2)
        forSeconds(3) {
            bs.hears(1)
            own.emitTelemetryJson("""{"st":"PRELAUNCH","fs":16,"vol":8.1,"nsat":12,"h":$GOOD}""")
        }
        drop("BOARD2")
        forSeconds(100) { bs.hears(1) }
        assertEquals(emptyList(), said, "the rocket's own")

        drop("BASE")
        quiet(100)
        assertEquals(emptyList(), said, "the base station's")
        station()
        forSeconds(100) { bs.hears(1) }
        assertEquals(emptyList(), said, "and neither when it is back")
    }

    // ── A launch nobody detected ─────────────────────────────────────────

    @Test
    fun aLaunchNobodyDetected_isSaidAndShownOnce() = bench {
        val bs = station()
        forSeconds(3) { bs.hears(1); bs.hears(2) }
        forSeconds(8) { bs.hears(1); bs.hears(2, height = 200, rate = 90) }
        assertEquals(listOf("now: Board 2. Launch not detected. No deployment."), said)
        assertEquals(
            MissedLaunchNotice("Launch Not Detected", VoiceWords.launchNotDetectedText("Board 2")), alerts.notice.value,
        )
        alerts.dismiss()
        forSeconds(5) { bs.hears(1); bs.hears(2, height = 900, rate = 90) }
        assertNull(alerts.notice.value, "closed, it stays away")
    }

    private companion object {
        const val GOOD = 0x100555      // every check it has is OK
        const val NO_IMU = 0x10055D    // the IMU's is BAD
    }
}
