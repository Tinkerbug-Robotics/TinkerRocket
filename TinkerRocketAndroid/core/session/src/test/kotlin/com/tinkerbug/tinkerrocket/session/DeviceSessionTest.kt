package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AccelCalStatus
import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.FlightStabilizationSendFlow
import com.tinkerbug.tinkerrocket.protocol.IMUOrientationMode
import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import com.tinkerbug.tinkerrocket.protocol.MagCalStatus
import com.tinkerbug.tinkerrocket.protocol.MagCalSubType
import com.tinkerbug.tinkerrocket.protocol.PadCalState
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.async
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.launch
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertSame
import kotlin.test.assertTrue
import com.tinkerbug.tinkerrocket.protocol.ConfigIdentityMsg

/**
 * DeviceSession behavior against the scripted [FakeFirmware], all under
 * runTest virtual time.  The iOS BLEDevice.swift flows are the reference:
 * connect choreography ORDER, readback folds, #377/#159/#385/#390 rules,
 * the #435 confirmation round-trip, and the disconnect wipe list.
 */
class DeviceSessionTest {

    private class Harness(val session: DeviceSession, val fw: FakeFirmware)

    private fun TestScope.startedSession(
        type: BleDeviceType = BleDeviceType.ROCKET,
        focusSeed: Int? = null,
        onUserFocus: ((Int) -> Unit)? = null,
        onIdentity: ((ConfigIdentityMsg, DeviceIdentityPusher) -> Unit)? = null,
        onRocketFix: ((TelemetryData, RocketKey) -> LastValidRocketFix?)? = null,
        fixLookup: ((RocketKey) -> LastValidRocketFix?)? = null,
        knownDevices: KnownDeviceStore? = null,
        ionosphere: IonosphereSource? = null,
        isFlown: ((RocketKey) -> Boolean)? = null,
        configure: FakeFirmware.() -> Unit = {},
    ): Harness {
        val fw = FakeFirmware(backgroundScope).apply(configure)
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-Test",
            initialDeviceType = type,
            clock = { currentTime },
            knownDevices = knownDevices,
            onUserFocus = onUserFocus,
            onIdentity = onIdentity,
            onRocketFix = onRocketFix,
            fixLookup = fixLookup,
            ionosphere = ionosphere,
            isFlown = isFlown,
        )
        focusSeed?.let { session.seedFocusRocket(it) }
        session.start()
        return Harness(session, fw)
    }

    // ── Connect choreography ─────────────────────────────────────────────

    @Test
    fun connectChoreographyOrder_timeSyncBeforeFileCccds() = runTest {
        val h = startedSession()
        runCurrent()
        // The exact op order up to the 1 s settle — time sync (cmd 9) lands
        // the INSTANT the command char is usable, BEFORE the file CCCDs.
        assertEquals(
            listOf(
                "mtu:517",
                "cccd:TELEMETRY",
                "write:COMMAND:9",
                "cccd:FILE_OPS",
                "cccd:FILE_TRANSFER",
            ),
            h.fw.ops.toList(),
        )
        // Time-sync payload is the injected clock (t=0 → 1970-01-01T00:00:00Z).
        val ts = h.fw.commandFrames.first { it[0].toInt() == BleCommandId.TIME_SYNC }
        assertContentEquals(Commands.timeSync(1970, 1, 1, 0, 0, 0), ts)

        // cmd 20 waits the full 1.0 s.
        advanceTimeBy(999)
        runCurrent()
        assertTrue(h.fw.ops.none { it == "write:COMMAND:20" })
        advanceTimeBy(1)
        runCurrent()
        assertTrue(h.fw.ops.contains("write:COMMAND:20"))
        // A rocket link never sends the BS focus pin.
        assertTrue(h.fw.ops.none { it == "write:COMMAND:45" })
    }

    @Test
    fun connectChoreography_baseStationRePinsFocusAfterConfig() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION, focusSeed = 7) {
            configIdentityJson =
                """{"type":"config_identity","uid":"b5","un":"BS","nid":1,"dt":"B"}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        val commandOps = h.fw.ops.filter { it.startsWith("write:COMMAND") }
        assertEquals(
            listOf("write:COMMAND:9", "write:COMMAND:20", "write:COMMAND:45"),
            commandOps,
        )
        assertEquals(listOf(7), h.fw.focusPins)
    }

    // ── Config readback fold ─────────────────────────────────────────────

    @Test
    fun configReadback_sentinelsKeepDefaults_andValuesLand() = runTest {
        val h = startedSession {
            configJson =
                """{"type":"config","sb1":42,"rcap":0.0,"kpang":-1.0,"iwind":-0.5,"lf":915.5}"""
            configPyroJson = null
        }
        advanceTimeBy(1000)
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertEquals(42, cfg.servoBias1)
        // #253 sentinels: rcap <= 0, kpang <= 0, iwind < 0 → keep defaults.
        assertEquals(60f, cfg.rateCapDps)
        assertEquals(2.0f, cfg.kpAngle)
        assertEquals(200f, cfg.integralSepThreshold)
        assertEquals(915.5f, cfg.loraFreqMHz)
    }

    @Test
    fun configReadback_rebuildsFromDefaults_butPreservesPyro() = runTest {
        val h = startedSession {
            configJson = """{"type":"config","sb1":42}"""
            configPyroJson = null
        }
        advanceTimeBy(1000)
        runCurrent()
        assertEquals(42, h.session.rocketConfig.value?.servoBias1)

        h.fw.emitTelemetryJson("""{"type":"config_pyro","p1e":true,"p1v":123.0}""")
        runCurrent()
        assertEquals(true, h.session.rocketConfig.value?.pyro1Enabled)

        // A fresh config frame with NO keys: non-pyro fields reset to
        // DEFAULTS (absent key never keeps the previous value), pyro carried.
        h.fw.emitTelemetryJson("""{"type":"config"}""")
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertEquals(0, cfg.servoBias1)          // NOT the previous 42
        assertEquals(true, cfg.pyro1Enabled)     // preserved from config_pyro
        assertEquals(123f, cfg.pyro1TriggerValue)
    }

    // ── Pyro continuity test (cmd 35) ────────────────────────────────────

    @Test
    fun pyroContTest_sendsFrameAndOpensTestingWindow() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        h.fw.emitTelemetry()   // a rocket not heard for 3 s is sent no pyro command
        runCurrent()

        h.session.sendPyroContTest(2)
        runCurrent()

        // Wire bytes: [35, channel] (golden-pinned in CommandsGoldenTest).
        assertContentEquals(
            Commands.pyroContTest(2),
            h.fw.commandFrames.first { it[0].toInt() == BleCommandId.PYRO_CONT_TEST },
        )
        // Per-channel window — only the tested channel shows TESTING.
        assertTrue(h.session.contTestPending(2))
        assertFalse(h.session.contTestPending(1))

        // Window is exactly the iOS 2.5 s round-trip allowance.
        advanceTimeBy(DeviceSession.CONT_TEST_PENDING_WINDOW_MS - 1)
        assertTrue(h.session.contTestPending(2))
        advanceTimeBy(1)
        assertFalse(h.session.contTestPending(2))

        // A re-test reopens (iOS: newer tap extends the deadline).
        h.fw.emitTelemetry()
        runCurrent()
        h.session.sendPyroContTest(2)
        runCurrent()
        assertTrue(h.session.contTestPending(2))
    }

    @Test
    fun mirrorPyroConfig_appliesAllFourChannels_onlyOverAReadback() = runTest {
        val h = startedSession { configPyroJson = null; configJson = null }
        runCurrent()
        val channels = List(4) { i ->
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(
                enabled = i == 1, mode = 1, value = 42f, maxTiltDeg = 10 + i,
                maxTiltEverDeg = 50 + i, minHeightM = 20f + i, minClimbMps = 30f + i,
            )
        }

        // No readback yet: the mirror must NOT fabricate a config, or the
        // dashboard would render defaults as device-reported truth (iOS
        // mirrors only inside `if var cfg = device.rocketConfig`).
        h.session.mirrorPyroConfig(channels)
        runCurrent()
        assertNull(h.session.rocketConfig.value)

        // Once a readback exists, the mirror lands — all four channels, the
        // same payload cmd 34 carried.
        h.fw.emitTelemetryJson("""{"type":"config_pyro","p1e":true,"p1v":1.0}""")
        runCurrent()
        h.session.mirrorPyroConfig(channels)
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertFalse(cfg.pyro1Enabled)            // the readback's true, overwritten
        assertTrue(cfg.pyro2Enabled)
        assertEquals(42f, cfg.pyro4TriggerValue)
        assertEquals(1, cfg.pyro3TriggerMode)
        // And the ascent settings, cmd 34's tail.
        assertEquals(
            listOf(10, 11, 12, 13),
            listOf(cfg.pyro1MaxTiltDeg, cfg.pyro2MaxTiltDeg, cfg.pyro3MaxTiltDeg, cfg.pyro4MaxTiltDeg),
        )
        assertEquals(
            listOf(50, 51, 52, 53),
            listOf(cfg.pyro1MaxTiltEverDeg, cfg.pyro2MaxTiltEverDeg, cfg.pyro3MaxTiltEverDeg, cfg.pyro4MaxTiltEverDeg),
        )
        assertEquals(
            listOf(20f, 21f, 22f, 23f),
            listOf(cfg.pyro1MinHeightM, cfg.pyro2MinHeightM, cfg.pyro3MinHeightM, cfg.pyro4MinHeightM),
        )
        assertEquals(
            listOf(30f, 31f, 32f, 33f),
            listOf(cfg.pyro1MinClimbMps, cfg.pyro2MinClimbMps, cfg.pyro3MinClimbMps, cfg.pyro4MinClimbMps),
        )
    }

    /**
     * The mirror holds delay until as cmd 34 carried it: the predicted tilt
     * and max delay of an ascent channel with it on, and 0 and 0 for one with
     * it off or in a recovery mode.
     */
    @Test
    fun mirrorPyroConfig_holdsDelayUntilAsItWentOnTheWire() = runTest {
        val h = startedSession { configPyroJson = null; configJson = null }
        runCurrent()
        h.fw.emitTelemetryJson("""{"type":"config_pyro","p1e":true,"p1v":1.0}""")
        runCurrent()
        val channels = listOf(
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(
                true, 3, 1.25f, 25, untilTiltOn = true, untilTiltDeg = 12, untilMaxDelayS = 15.5f,
            ),
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(
                true, 2, 0.75f, 15, untilTiltOn = false, untilTiltDeg = 9, untilMaxDelayS = 20f,
            ),
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(
                true, 0, 2.5f, untilTiltOn = true, untilTiltDeg = 9, untilMaxDelayS = 20f,
            ),
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(false, 1, 150f),
        )
        h.session.mirrorPyroConfig(channels)
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertEquals(
            listOf<Int?>(12, 0, 0, 0),
            listOf(cfg.pyro1UntilTiltDeg, cfg.pyro2UntilTiltDeg, cfg.pyro3UntilTiltDeg, cfg.pyro4UntilTiltDeg),
        )
        assertEquals(
            listOf<Float?>(15.5f, 0f, 0f, 0f),
            listOf(cfg.pyro1UntilMaxDelayS, cfg.pyro2UntilMaxDelayS, cfg.pyro3UntilMaxDelayS, cfg.pyro4UntilMaxDelayS),
        )
    }

    /**
     * FakeFirmware with [FakeFirmware.pyroConfigEcho] takes a cmd 34 and
     * states it back as config_pyro + config_pyro_lim, delay until included;
     * the session folds both, and the next connect's readback says the same.
     */
    @Test
    fun cmd34_roundTripsThroughTheFakeRocketsReadback() = runTest {
        val h = startedSession { configPyroJson = null; configJson = null; pyroConfigEcho = true }
        runCurrent()
        val channels = listOf(
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(true, 0, 2.5f),
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(true, 1, 150f),
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(
                true, 3, 1.25f, 25, 60, 152.4f, 45.72f, untilTiltOn = true, untilTiltDeg = 10, untilMaxDelayS = 10f,
            ),
            com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig(
                true, 2, 0.75f, 15, 45, 30.5f, 20f, untilTiltOn = false, untilTiltDeg = 9, untilMaxDelayS = 20f,
            ),
        )
        h.session.sendCommandFrame(com.tinkerbug.tinkerrocket.protocol.Commands.pyroConfig(channels))
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertEquals(3, cfg.pyro3TriggerMode)
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        assertEquals(60, cfg.pyro3MaxTiltEverDeg)
        assertEquals(152.4f, cfg.pyro3MinHeightM)
        assertEquals(10, cfg.pyro3UntilTiltDeg)
        assertEquals(10f, cfg.pyro3UntilMaxDelayS)
        assertEquals(0, cfg.pyro4UntilTiltDeg)
        assertEquals(0f, cfg.pyro4UntilMaxDelayS)
        // Recovery channels carry none.
        assertNull(cfg.pyro1UntilTiltDeg)
        assertEquals(com.tinkerbug.tinkerrocket.protocol.PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroLimitsSource)
        // The fake now answers cmd 20 with the same.
        val lim = assertNotNull(h.fw.configPyroLimJson)
        assertTrue("\"p3ut\":10,\"p3um\":10.00" in lim, lim)
        assertTrue("\"p4ut\":0,\"p4um\":0.00" in lim, lim)
        assertFalse("p1ut" in lim || "p2ut" in lim, lim)
        assertFalse(h.session.hasReceivedTelemetry.value)
    }

    /** config_pyro_lim folds into the readback after config_pyro, and is no telemetry. */
    @Test
    fun configPyroLim_foldsIntoTheReadback_notTelemetry() = runTest {
        val h = startedSession { configPyroJson = null; configJson = null }
        runCurrent()
        h.fw.emitTelemetryJson(
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc","fnv":true}""",
        )
        runCurrent()
        h.fw.emitTelemetryJson("""{"type":"config_pyro_lim","p3te":60,"p3h":152.4,"p3c":45.7,"src":"fc"}""")
        runCurrent()
        val cfg = assertNotNull(h.session.rocketConfig.value)
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        assertEquals(60, cfg.pyro3MaxTiltEverDeg)
        assertEquals(152.4f, cfg.pyro3MinHeightM)
        assertEquals(45.7f, cfg.pyro3MinClimbMps)
        assertEquals(com.tinkerbug.tinkerrocket.protocol.PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroLimitsSource)
        assertFalse(h.session.hasReceivedTelemetry.value)
    }

    /** #1231: the mirror yields to the flight computer's own echo. */
    @Test
    fun pyroMirror_yieldsToFlightComputerEcho() = runTest {
        // The canned cmd-20 readback (p1e true, no source key) would land on
        // top of the frames below; suppressed, as the mirror test above does.
        val h = startedSession { configPyroJson = null; configJson = null }
        runCurrent()
        val channels = listOf(
            PyroChannelConfig(true, 1, 150f),
            PyroChannelConfig(false, 0, 1f),
            PyroChannelConfig(false, 0, 0f),
            PyroChannelConfig(false, 0, 0f),
        )
        // FC-sourced and the rail is on: the FC's report will echo the write,
        // so the tiles must NOT jump ahead of it.
        h.fw.emitTelemetry(pwrPinOn = true)
        h.fw.emitTelemetryJson("""{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"src":"fc","fnv":true}""")
        runCurrent()
        h.session.mirrorPyroConfig(channels)
        runCurrent()
        assertFalse(assertNotNull(h.session.rocketConfig.value).pyro1Enabled)

        // The OC's cache: no echo is coming, so the mirror still applies.
        h.fw.emitTelemetryJson("""{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"src":"oc"}""")
        runCurrent()
        h.session.mirrorPyroConfig(channels)
        runCurrent()
        assertTrue(assertNotNull(h.session.rocketConfig.value).pyro1Enabled)

        // FC-sourced but the rail has since gone off: nothing can echo.
        h.fw.emitTelemetryJson("""{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"src":"fc","fnv":true}""")
        h.fw.emitTelemetry(pwrPinOn = false)
        runCurrent()
        h.session.mirrorPyroConfig(channels)
        runCurrent()
        assertTrue(assertNotNull(h.session.rocketConfig.value).pyro1Enabled)
    }

    // ── Identity readback ────────────────────────────────────────────────

    @Test
    fun identityReadback_appliesFields_andDeviceTypeRules() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        val id = h.session.identity.value
        assertEquals("a1b2c3d4", id.unitId)
        assertEquals("Atlas", id.unitName)
        assertEquals(1, id.networkId)
        assertEquals(3, id.rocketId)
        assertEquals(BleDeviceType.ROCKET, id.deviceType)
        assertEquals("abc1234+20260722-0900", id.firmwareVersion)

        // Unrecognized "dt" keeps the previous type (iOS rawValue init fails)…
        h.fw.emitTelemetryJson("""{"type":"config_identity","dt":"X"}""")
        runCurrent()
        assertEquals(BleDeviceType.ROCKET, h.session.identity.value.deviceType)
        // …but "?" is a VALID raw value and really sets UNKNOWN (iOS parity).
        h.fw.emitTelemetryJson("""{"type":"config_identity","dt":"?"}""")
        runCurrent()
        assertEquals(BleDeviceType.UNKNOWN, h.session.identity.value.deviceType)
    }

    @Test
    fun fcIdentity_updatesOnlyFcFirmware() = runTest {
        val h = startedSession { fcIdentityJson = """{"type":"fc_identity","fc_fw":"fc99"}""" }
        advanceTimeBy(1000)
        runCurrent()
        assertEquals("fc99", h.session.identity.value.fcFirmwareVersion)
        assertEquals("abc1234+20260722-0900", h.session.identity.value.firmwareVersion)
    }

    @Test
    fun fcIdentity_gnssReceiverIsSetClearedAndKept() = runTest {
        // The V9 names the receiver it found; "" (GNSS-absent) clears it; an
        // OC that predates the key leaves it as it was.
        val h = startedSession {
            fcIdentityJson = """{"type":"fc_identity","fc_fw":"fc99","fc_board":"V9","oc_board":"V9","fc_gnss":"mosaic-G5"}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        assertEquals("mosaic-G5", h.session.identity.value.fcGnss)
        h.fw.emitTelemetryJson("""{"type":"fc_identity","fc_fw":"fc99","fc_board":"V9","oc_board":"V9"}""")
        runCurrent()
        assertEquals("mosaic-G5", h.session.identity.value.fcGnss)
        h.fw.emitTelemetryJson("""{"type":"fc_identity","fc_fw":"fc99","fc_board":"V9","oc_board":"V9","fc_gnss":""}""")
        runCurrent()
        assertNull(h.session.identity.value.fcGnss)
        assertEquals("V9", h.session.identity.value.fcBoardRev)
    }

    // ── imu_orient caching gate ──────────────────────────────────────────

    @Test
    fun imuOrient_settingCachedOnlyWhenConfigExists() = runTest {
        val h = startedSession {
            configJson = null
            configPyroJson = null
            configIdentityJson = null
            pushEchoWithConfig = false
        }
        runCurrent()
        // Before any config readback: name/mode land, "set" is NOT cached.
        // NOTE: the imu_orient JSON 'mode' uses the IMUOrientationMode enum
        // raws (0 default / 1 manual / 2 autoSnap / 3 autoExact) — NOT the
        // packed telemetry 'imo' bitfield encoding (1 default / 2 manual /
        // 3 auto).  Two different wire vocabularies for the same concept.
        h.fw.emitTelemetryJson("""{"type":"imu_orient","name":"+X","mode":1,"set":255}""")
        runCurrent()
        assertEquals("+X", h.session.imuOrientationName.value)
        assertEquals(IMUOrientationMode.MANUAL, h.session.imuOrientationMode.value)
        assertNull(h.session.rocketConfig.value)

        h.fw.emitTelemetryJson("""{"type":"config"}""")
        runCurrent()
        assertNull(h.session.rocketConfig.value?.imuOrientSetting)

        h.fw.emitTelemetryJson("""{"type":"imu_orient","name":"-Z r90","mode":3,"set":3}""")
        runCurrent()
        assertEquals(3, h.session.rocketConfig.value?.imuOrientSetting)
        assertEquals("-Z r90", h.session.imuOrientationName.value)
    }

    // ── #377 telemetry gate ──────────────────────────────────────────────

    @Test
    fun hasReceivedTelemetry_falseUntilFirstRealFrame() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        // Config/identity/echo readbacks arrived on the telemetry char — the
        // gate must NOT flip for them (they are not telemetry frames).
        assertNotNull(h.session.rocketConfig.value)
        assertFalse(h.session.hasReceivedTelemetry.value)

        h.fw.emitTelemetry(state = "READY")
        runCurrent()
        assertTrue(h.session.hasReceivedTelemetry.value)
    }

    @Test
    fun hasReceivedTelemetry_relayedFrameAlsoConfirms() = runTest {
        // iOS PowerStateGateTests.RelayedFrame_AlsoConfirms: the gate flips
        // BEFORE the relay early-return.
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson = null
        }
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1)
        runCurrent()
        assertTrue(h.session.hasReceivedTelemetry.value)
    }

    @Test
    fun hasReceivedTelemetry_garbageFrameDoesNotConfirm() = runTest {
        // iOS PowerStateGateTests.GarbageFrame_DoesNotConfirm.
        val h = startedSession { configJson = null; configPyroJson = null; configIdentityJson = null; pushEchoWithConfig = false }
        runCurrent()
        h.fw.emitTelemetryJson("not json at all")
        runCurrent()
        assertFalse(h.session.hasReceivedTelemetry.value)
    }

    @Test
    fun hasReceivedTelemetry_firstFrameConfirmsPowerOff() = runTest {
        // iOS PowerStateGateTests.FirstFrame_ConfirmsPowerOff: a frame with
        // pwr_pin OFF still confirms (the point is KNOWING, not being on).
        val h = startedSession()
        runCurrent()
        h.fw.emitTelemetry(state = "READY", pwrPinOn = false)
        runCurrent()
        assertTrue(h.session.hasReceivedTelemetry.value)
        assertFalse(h.session.telemetry.value.pwrPinOn)
    }

    @Test
    fun relayedEmptyUnitName_neverClobbersLearnedName() = runTest {
        // iOS RemoteRocket.updateTelemetry guards !name.isEmpty.
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson = null
        }
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas")
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "")
        runCurrent()
        assertEquals("Atlas", h.session.remoteRockets.value.single().unitName)
    }

    @Test
    fun relayedHardwareId_isTheLastFramesWord_neverHeldOver() = runTest {
        // Unlike the name: "" is the base station taking its word back (the
        // board restarted, or another was switched on in its place), and a
        // frame with no "rui" is a board whose beacons carry none.  iOS
        // RemoteRocket.relayedUnitID.
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson = null
        }
        runCurrent()
        fun relayed() = h.session.remoteRockets.value.single()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas", sourceUnitId = "a1b2c3d4")
        runCurrent()
        assertEquals("a1b2c3d4", relayed().relayedUnitId)
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitId = "")
        runCurrent()
        assertEquals("", relayed().relayedUnitId)
        assertEquals("Atlas", relayed().unitName)
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas")
        runCurrent()
        assertNull(relayed().relayedUnitId)
    }

    // ── #159 power-on watchdog ───────────────────────────────────────────

    @Test
    fun poweringOn_watchdogClearsAfter180s() = runTest {
        val h = startedSession()
        runCurrent()
        h.session.beginPowerOn()
        runCurrent()
        assertTrue(h.session.poweringOn.value)
        assertTrue(h.fw.ops.contains("write:COMMAND:8"))
        advanceTimeBy(179_999)
        runCurrent()
        assertTrue(h.session.poweringOn.value)
        advanceTimeBy(1)
        runCurrent()
        assertFalse(h.session.poweringOn.value)
    }

    @Test
    fun poweringOn_clearedByPwrPinOnFrame() = runTest {
        val h = startedSession { powerToggleReplyDelayMs = 5_000 }
        runCurrent()
        h.session.beginPowerOn()
        runCurrent()
        assertTrue(h.session.poweringOn.value)
        advanceTimeBy(5_000)
        runCurrent()
        assertFalse(h.session.poweringOn.value)
        assertTrue(h.session.telemetry.value.pwrPinOn)
    }

    // ── File list paging ─────────────────────────────────────────────────

    @Test
    fun fileList_writeThenDelayedExplicitRead_hasMoreEdges() = runTest {
        val h = startedSession {
            repeat(12) { deviceFiles += FakeFirmware.FakeFile("flight_$it.bin", ByteArray(10)) }
        }
        runCurrent()
        h.session.requestFileList(0)
        runCurrent()
        assertTrue(h.fw.ops.contains("write:COMMAND:2"))
        // The list rides the EXPLICIT read 0.5 s later — nothing lands early.
        assertTrue(h.session.files.value.isEmpty())
        assertTrue(h.fw.ops.none { it == "read:FILE_OPS" })
        advanceTimeBy(500)
        runCurrent()
        assertTrue(h.fw.ops.contains("read:FILE_OPS"))
        assertEquals(5, h.session.files.value.size)
        assertTrue(h.session.hasMoreFiles.value)
        assertEquals(0, h.session.currentPage.value)

        // Last, partial page: 12 files → page 2 has 2 entries, no more.
        h.session.requestFileList(2)
        advanceTimeBy(500)
        runCurrent()
        assertEquals(2, h.session.files.value.size)
        assertFalse(h.session.hasMoreFiles.value)
        assertEquals(2, h.session.currentPage.value)
    }

    @Test
    fun fileList_exactMultipleOfPageSize_showsPhantomMorePage() = runTest {
        val h = startedSession {
            repeat(10) { deviceFiles += FakeFirmware.FakeFile("flight_$it.bin", ByteArray(10)) }
        }
        runCurrent()
        // Page 1 is FULL (files 5..9) → the count==5 heuristic claims more…
        h.session.requestFileList(1)
        advanceTimeBy(500)
        runCurrent()
        assertEquals(5, h.session.files.value.size)
        assertTrue(h.session.hasMoreFiles.value)
        // …and the final page is empty (pinned iOS behavior).
        h.session.requestFileList(2)
        advanceTimeBy(500)
        runCurrent()
        assertEquals(0, h.session.files.value.size)
        assertFalse(h.session.hasMoreFiles.value)
    }

    // ── #390 staleness worsen-only ───────────────────────────────────────

    @Test
    fun effectiveDataStatus_worsensOnlyPast3000ms_onRssiTick() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson = null   // keep the seeded BS type
        }
        runCurrent()
        // Emit OFF the ticker epoch so the 2 s ticks observe ages 1000/3000/
        // 5000 — age 3000 must stay LIVE, pinning the strict `> 3000` rule
        // (an `>= 3000` or any 2000-4000 threshold fails this test).
        advanceTimeBy(1000)
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas", dataStatusRaw = 0)
        runCurrent()
        assertEquals(1, h.session.focusRocketId.value)
        assertEquals(TelemetryData.DataStatus.LIVE, h.session.effectiveDataStatus.value)

        // Tick at 2 s: age 1000 ≤ 3000 → LIVE.
        advanceTimeBy(1000)
        runCurrent()
        assertEquals(1000L, h.session.focusedRelayAgeMs.value)
        assertEquals(TelemetryData.DataStatus.LIVE, h.session.effectiveDataStatus.value)

        // Tick at 4 s: age EXACTLY 3000 → still LIVE (strictly greater).
        advanceTimeBy(2000)
        runCurrent()
        assertEquals(3000L, h.session.focusedRelayAgeMs.value)
        assertEquals(TelemetryData.DataStatus.LIVE, h.session.effectiveDataStatus.value)

        // Tick at 6 s: age 5000 > 3000 → worsened to STALE while the frame
        // still SAYS live (the BS re-push freeze this overlay exists for).
        advanceTimeBy(2000)
        runCurrent()
        assertEquals(TelemetryData.DataStatus.STALE, h.session.effectiveDataStatus.value)
        assertEquals(TelemetryData.DataStatus.LIVE, h.session.telemetry.value.dataStatus)
        assertEquals(5000L, h.session.effectiveDataAgeMs.value)

        // SYNCING is never overridden by the overlay.
        h.fw.emitTelemetry(sourceRocketId = 1, dataStatusRaw = 2)
        runCurrent()
        assertEquals(TelemetryData.DataStatus.SYNCING, h.session.effectiveDataStatus.value)

        // A fresh LIVE frame does NOT improve the overlay mid-tick (the age
        // only refreshes on the 2 s tick — iOS parity)…
        h.fw.emitTelemetry(sourceRocketId = 1, dataStatusRaw = 0)
        runCurrent()
        assertEquals(TelemetryData.DataStatus.STALE, h.session.effectiveDataStatus.value)
        // …and the next tick recomputes the age from the fresh frame → LIVE.
        advanceTimeBy(2000)
        runCurrent()
        assertEquals(TelemetryData.DataStatus.LIVE, h.session.effectiveDataStatus.value)

        // A frame-carried STALE stays STALE even with a fresh age (worsen-only).
        h.fw.emitTelemetry(sourceRocketId = 1, dataStatusRaw = 1, dataAgeMs = 9000)
        runCurrent()
        assertEquals(TelemetryData.DataStatus.STALE, h.session.effectiveDataStatus.value)
        assertEquals(9000L, h.session.effectiveDataAgeMs.value)
    }

    /**
     * #2157, T05-S1: a phone that connects while a rocket is silent gets its
     * last packet from the base station, with the packet's age. The rocket was
     * last heard then, not when the phone connected.
     */
    @Test
    fun aRocketFirstHeardWhileSilent_isAsOldAsItsPacket() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson = null   // keep the seeded BS type
        }
        runCurrent()
        h.fw.emitTelemetry(sourceRocketId = 1, dataStatusRaw = 1, dataAgeMs = 240_000)
        runCurrent()
        val first = h.session.remoteRockets.value.single()
        assertEquals(240_000L, currentTime - first.lastSeenMs)
        assertIs<RocketFreshness.Lost>(RocketFreshness.from(first.lastSeenMs, currentTime))

        // The next repeat does not move it: the time since goes on counting.
        advanceTimeBy(2_000)
        h.fw.emitTelemetry(sourceRocketId = 1, dataStatusRaw = 1, dataAgeMs = 242_000)
        runCurrent()
        assertEquals(first.lastSeenMs, h.session.remoteRockets.value.single().lastSeenMs)

        // Heard again: now.
        h.fw.emitTelemetry(sourceRocketId = 1, dataStatusRaw = 0)
        runCurrent()
        assertEquals(currentTime, h.session.remoteRockets.value.single().lastSeenMs)
    }

    @Test
    fun relayedTelemetry_onlyFocusedRocketMirrors() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson = null
        }
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas")
        runCurrent()
        h.fw.emitTelemetry(state = "BOOST", sourceRocketId = 2, sourceUnitName = "Nova")
        runCurrent()
        // Focus latched on the FIRST rocket heard; rocket 2 tracked but not mirrored.
        assertEquals(1, h.session.focusRocketId.value)
        assertEquals("READY", h.session.telemetry.value.state)
        assertEquals(
            listOf(1, 2),
            h.session.remoteRockets.value.map { it.rocketId },
        )
        // Explicit switch re-pins immediately from the roster cache + cmd 45.
        h.session.setFocusRocket(2)
        runCurrent()
        assertEquals("BOOST", h.session.telemetry.value.state)
        assertEquals(listOf(2), h.fw.focusPins)
    }

    // ── Focus pin: user switch, fix re-latch, self-heal (#1040 #1042 #1052) ──

    /** A fleet-cache stand-in: one fix per rocket id, keyed the way the fleet keys it. */
    private class FixCache {
        val fixes = mutableMapOf<Int, LastValidRocketFix>()
        fun record(t: TelemetryData, key: RocketKey): LastValidRocketFix? {
            LastValidRocketFix.fromTelemetry(t, key.rocketId, 0L)?.let { fixes[key.rocketId] = it }
            return fixes[key.rocketId]
        }
        fun lookup(key: RocketKey): LastValidRocketFix? = fixes[key.rocketId]
    }

    @Test
    fun setFocusRocket_reportsTheSwitchToTheFleet_beforeTheWire() = runTest {
        val notified = mutableListOf<Int>()
        val h = startedSession(type = BleDeviceType.BASE_STATION, onUserFocus = { notified += it }) {
            configIdentityJson = null
        }
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1)
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 2)
        runCurrent()
        assertEquals(emptyList<Int>(), notified, "the auto-latch is noteAutoFocus's, not this hook's")
        h.session.setFocusRocket(2)
        runCurrent()
        // #1040: the fleet's sticky map hears about it (it used to hear nothing,
        // so every reconnect re-seeded and re-pushed rocket 1).
        assertEquals(listOf(2), notified)
        assertEquals(listOf(2), h.fw.focusPins)
    }

    @Test
    fun setFocusRocket_toARocketWithNoFix_clearsTheLatchedFix() = runTest {
        val cache = FixCache()
        val h = startedSession(
            type = BleDeviceType.BASE_STATION,
            onRocketFix = cache::record, fixLookup = cache::lookup,
        ) { configIdentityJson = null }
        runCurrent()
        // Rocket 1 recovered with a good fix; rocket 2 under canopy with 3 sats.
        h.fw.emitTelemetryJson("""{"st":"LANDED","rid":1,"lat":33.7,"lon":-118.4,"nsat":8}""")
        h.fw.emitTelemetryJson("""{"st":"DESCENT","rid":2,"lat":33.9,"lon":-118.1,"nsat":3}""")
        runCurrent()
        assertEquals(1, h.session.focusRocketId.value)
        assertEquals(1, assertNotNull(h.session.lastValidRocketFix.value).rocketId)
        // Tap rocket 2: #1042 — the arrow/marker must NOT keep pointing at rocket 1.
        h.session.setFocusRocket(2)
        runCurrent()
        assertNull(h.session.lastValidRocketFix.value, "a cache miss blanks the fix, iOS-style")
        // Back to rocket 1: its fix re-latches from the cache.
        h.session.setFocusRocket(1)
        runCurrent()
        assertEquals(33.7, assertNotNull(h.session.lastValidRocketFix.value).latitude, 1e-9)
    }

    @Test
    fun focusPin_healsToTheLiveRocket_onceGraceHasPassedAndThePinIsStale() = runTest {
        val notified = mutableListOf<Int>()
        val h = startedSession(type = BleDeviceType.BASE_STATION, onUserFocus = { notified += it }) {
            configIdentityJson = null
        }
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1)   // t=0: auto-latch 1
        runCurrent()
        // Rocket 1 goes silent; rocket 2 is relayed every 5 s.
        repeat(7) {
            advanceTimeBy(5_000)
            h.fw.emitTelemetry(state = "BOOST", sourceRocketId = 2)
            runCurrent()
            if (currentTime < DeviceSession.FOCUS_PIN_GRACE_MS) {
                assertEquals(1, h.session.focusRocketId.value, "no heal inside the grace window (t=$currentTime)")
            }
        }
        // t=35 s: past the 20 s grace, rocket 1 silent for 35 s ≥ 15 s → healed.
        assertEquals(2, h.session.focusRocketId.value)
        assertEquals("BOOST", h.session.telemetry.value.state, "mirror moved with the pin")
        assertEquals(listOf(2), notified, "#1040: the fleet map is healed too, or adopt() resurrects the wedge")
        // [1] is the connect choreography's re-pin of the auto-latch (1 s after
        // cmd 20); [2] is the heal's own push.
        assertEquals(listOf(1, 2), h.fw.focusPins, "cmd 45 re-pins the base station")
    }

    @Test
    fun focusPin_holdsWhileThePinnedRocketIsStillHeard() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) { configIdentityJson = null }
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1)
        runCurrent()
        // Two rockets alternating for a minute: the sticky pin never moves.
        repeat(12) {
            advanceTimeBy(5_000)
            h.fw.emitTelemetry(state = "READY", sourceRocketId = 1)
            h.fw.emitTelemetry(state = "BOOST", sourceRocketId = 2)
            runCurrent()
        }
        assertEquals(1, h.session.focusRocketId.value)
        // Only the connect choreography's re-pin of the auto-latch — no heal push.
        assertEquals(listOf(1), h.fw.focusPins, "no heal → no second cmd 45")
    }

    @Test
    fun seededFocus_isProtectedByTheGrace_thenHealsIfNeverHeard() = runTest {
        // Reconnect re-seed (iOS BLEFleet.adopt): rocket 7 pinned before start.
        val h = startedSession(type = BleDeviceType.BASE_STATION, focusSeed = 7) {
            configIdentityJson = null
        }
        advanceTimeBy(1000)
        runCurrent()
        // Rocket 3 speaks first after the reconnect — inside the grace the pin holds.
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 3)
        runCurrent()
        assertEquals(7, h.session.focusRocketId.value)
        advanceTimeBy(10_000)
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 3)
        runCurrent()
        assertEquals(7, h.session.focusRocketId.value)
        // 25 s in: rocket 7 has never been heard this session → stale → heal.
        advanceTimeBy(15_000)
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 3)
        runCurrent()
        assertEquals(3, h.session.focusRocketId.value)
    }

    /** The fleet's flown latch as the app wires it: every frame through [FleetManager.countsAsFlown]. */
    private class FlownLatch {
        val flown = mutableSetOf<RocketKey>()
        fun note(t: TelemetryData, key: RocketKey): LastValidRocketFix? {
            if (FleetManager.countsAsFlown(t)) flown += key
            return null
        }
    }

    @Test
    fun focusPin_staysOnARocketThatHasFlown_whenItGoesQuiet() = runTest {
        // #1676 (iOS testHeal_leavesAPinnedRocketThatHasFlownAlone).
        val latch = FlownLatch()
        val h = startedSession(
            type = BleDeviceType.BASE_STATION,
            onRocketFix = latch::note,
            isFlown = { it in latch.flown },
        ) { configIdentityJson = null }
        runCurrent()
        h.fw.emitTelemetryJson("""{"st":"INFLIGHT","fs":1,"rid":1,"run":"Booster"}""")   // auto-latch 1
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 2)
        runCurrent()
        assertEquals(1, h.session.focusRocketId.value)
        assertEquals(setOf(RocketKey(0, 1)), latch.flown, "the pad rocket has not flown")

        // Rocket 1 lands out of range; rocket 2 is relayed from the pad every
        // 5 s for a minute: well past the grace window and the 15 s staleness
        // that heal a rocket that never flew.
        repeat(12) {
            advanceTimeBy(5_000)
            h.fw.emitTelemetry(state = "READY", sourceRocketId = 2)
            runCurrent()
        }
        assertEquals(1, h.session.focusRocketId.value, "the rocket being recovered keeps the screen")
        assertEquals("INFLIGHT", h.session.telemetry.value.state, "the pad rocket's frames do not take over the mirror")
        assertEquals(listOf(1), h.fw.focusPins, "no heal → no second cmd 45")

        // Follow still moves it on purpose.
        h.session.setFocusRocket(2)
        runCurrent()
        assertEquals(2, h.session.focusRocketId.value)
    }

    // ── Transmit slots (#1676 item 7, base station cmd 82) ──────────────

    private val bsIdentity =
        """{"type":"config_identity","uid":"b5","un":"BS","nid":1,"dt":"B"}"""

    /** Always on, with no switch (user 2026-12-28). iOS testABaseStationWithItsSlotsOffIsTurnedOn. */
    @Test
    fun txSlots_aBaseStationWithItsSlotsOff_isTurnedOn_oncePerConnection() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson = bsIdentity
            configPyroJson = null
            txSlots = false
        }
        advanceTimeBy(1000)
        runCurrent()
        fun sent() = h.fw.commandFrames.filter { it[0].toInt() == 82 }.map { it.toList() }
        assertEquals(listOf(listOf<Byte>(82, 1)), sent())
        assertEquals(true, h.fw.txSlots, "the base station saved it")
        assertEquals(true, h.session.rocketConfig.value?.loraTxSlots, "and its readback says so")

        // One that does not take it is not asked again and again.
        h.fw.emitTelemetryJson(FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") + ""","lts":false}""")
        runCurrent()
        assertEquals(1, sent().size)
    }

    @Test
    fun txSlots_neverSentWhereTheyAreOn_norToFirmwareThatPredatesThem_norToARocket() = runTest {
        for (slots in listOf(true, null)) {
            val h = startedSession(type = BleDeviceType.BASE_STATION) {
                configIdentityJson = bsIdentity
                configPyroJson = null
                txSlots = slots
            }
            advanceTimeBy(1000)
            runCurrent()
            assertEquals(slots, assertNotNull(h.session.rocketConfig.value).loraTxSlots)
            assertTrue(h.fw.commandFrames.none { it[0].toInt() == 82 }, "$slots")
        }
        // A rocket link: slots are the base station's to run.
        val rocket = startedSession { txSlots = false }
        advanceTimeBy(1000)
        runCurrent()
        assertTrue(rocket.fw.commandFrames.none { it[0].toInt() == 82 })
    }

    // ── Identity readback hand-off (#1041) ───────────────────────────────

    @Test
    fun configIdentity_goesToTheFleetHook_andNotToTheRegistryTwice() = runTest {
        val seen = mutableListOf<ConfigIdentityMsg>()
        val store = KnownDeviceStore(InMemoryKnownStorage(), nowEpochMillis = { 0L })
        val h = startedSession(
            knownDevices = store,
            onIdentity = { msg, _ -> seen += msg },
        ) {
            configIdentityJson = """{"type":"config_identity","uid":"u-1","un":"Atlas","nid":2,"rid":1,"dt":"R"}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        assertEquals(1, seen.size)
        assertEquals("u-1", seen.single().unitId)
        assertEquals("Atlas", h.session.identity.value.unitName)
        // With a fleet hook the session leaves the registry to the fleet.
        assertNull(store.device("u-1"), "registry fold is the fleet's job when the hook is wired")
    }

    @Test
    fun configIdentity_withoutAFleet_stillFoldsIntoTheRegistry() = runTest {
        val store = KnownDeviceStore(InMemoryKnownStorage(), nowEpochMillis = { 0L })
        startedSession(knownDevices = store) {
            configIdentityJson = """{"type":"config_identity","uid":"u-2","un":"Nova","nid":2,"rid":2,"dt":"R"}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        assertEquals("Nova", assertNotNull(store.device("u-2")).name)
    }

    @Test
    fun fcIdentity_thatBeatsTheConfigIdentity_landsOnceTheBoardIsNamed() = runTest {
        // #1676 item 5: the OC's fc_identity can arrive before the readback
        // that says which registry record it belongs to.
        val store = KnownDeviceStore(InMemoryKnownStorage(), nowEpochMillis = { 0L })
        val h = startedSession(knownDevices = store) {
            configIdentityJson = null
            fcIdentityJson = """{"type":"fc_identity","fc_fw":"ab12cd34-v9+20261001-0900","fc_board":"V9","oc_board":"V10"}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        assertEquals("ab12cd34-v9+20261001-0900", h.session.identity.value.fcFirmwareVersion)
        assertTrue(store.devices.value.isEmpty(), "no unit ID yet, so no record to write")

        h.fw.emitTelemetryJson(
            """{"type":"config_identity","uid":"u-3","un":"Dart","nid":7,"rid":3,"dt":"R","fw":"ee4fe786-v10+20261019-1830"}""",
        )
        runCurrent()
        val rec = assertNotNull(store.device("u-3"))
        assertEquals("ee4fe786-v10+20261019-1830", rec.ocFirmware)
        assertEquals("ab12cd34-v9+20261001-0900", rec.fcFirmware)
        assertEquals("V9", rec.fcBoard)
        assertEquals("V10", rec.ocBoard)
    }

    // ── Connection lifecycle (#1053 #1066) ───────────────────────────────

    @Test
    fun close_runsTheDisconnectTeardown_withoutATransportEvent() = runTest {
        // #1053: FleetManager closes the session from its own UNDISPATCHED
        // watcher, which cancels sessionScope before the session's collector
        // ever sees TransportEvent.Disconnected — so close() must do the
        // teardown itself. Modelled here by never firing the event.
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        assertTrue(h.session.isConnected.value)
        h.session.close()
        runCurrent()
        assertFalse(h.session.isConnected.value, "the wipe ran")
        assertNull(h.session.rocketConfig.value)
    }

    @Test
    fun close_failsAnInFlightDownload_insteadOfHangingTheCaller() = runTest {
        val h = startedSession {
            deviceFiles += FakeFirmware.FakeFile("flight_001.bin", ByteArray(4096))
            downloadScript = FakeFirmware.DownloadScript(stallAfterChunks = 1)
        }
        advanceTimeBy(1000)
        runCurrent()
        val result = async { h.session.downloadFile("flight_001.bin") }
        runCurrent()
        advanceTimeBy(50)
        runCurrent()
        h.session.close()
        runCurrent()
        assertEquals(DownloadResult.Disconnected, result.await())
    }

    @Test
    fun choreography_survivesAFailedMtuAndAFailedFileCccd() = runTest {
        // #1066: one failed step used to abandon every step after it while
        // isConnected was already true — a "Connected" session with no
        // readback and no focus pin.
        val h = startedSession(type = BleDeviceType.BASE_STATION, focusSeed = 4) {
            failMtu = true
            failCccdFor += TrCharacteristic.FILE_OPS
            configIdentityJson =
                """{"type":"config_identity","uid":"b1","un":"BS","nid":1,"dt":"B"}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        assertTrue(h.session.isConnected.value)
        val commandOps = h.fw.ops.filter { it.startsWith("write:COMMAND") }
        assertEquals(
            listOf("write:COMMAND:9", "write:COMMAND:20", "write:COMMAND:45"),
            commandOps,
            "time sync, readback and the focus pin all still land",
        )
        assertTrue(h.fw.notifying.contains(TrCharacteristic.FILE_TRANSFER),
            "a failed FILE_OPS CCCD does not cost FILE_TRANSFER")
    }

    @Test
    fun choreography_dropsTheLinkWhenTelemetryCannotSubscribe() = runTest {
        // Telemetry is the one load-bearing step: better to hand the link back
        // to the reconnect ladder than to sit "Connected" with no data.
        val h = startedSession {
            failCccdFor += TrCharacteristic.TELEMETRY
        }
        advanceTimeBy(1000)
        runCurrent()
        assertFalse(h.session.isConnected.value)
        assertTrue(h.fw.ops.contains("disconnect"), "the transport is handed back")
        assertTrue(h.fw.ops.none { it == "write:COMMAND:20" }, "no readback on a dead link")
    }

    // ── Sim stop + ground test (#1061 #1084) ─────────────────────────────

    @Test
    fun stopSimulation_relaysToTheFocusedRocketOnABaseStationLink() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION, focusSeed = 3) {
            configIdentityJson = null
        }
        advanceTimeBy(1000)
        runCurrent()
        h.session.markSimLaunched()
        runCurrent()
        h.session.stopSimulation()
        runCurrent()
        // #1061: wrapped for rocket 3 — a bare cmd 7 on a BS link would hit
        // whoever the BS is pinned to, or nobody.
        val last = h.fw.commandFrames.last()
        assertContentEquals(Commands.relayToRocket(3, Commands.bare(BleCommandId.SIM_STOP)), last)
        assertFalse(h.session.simLaunched.value, "the banner clears with the send")
    }

    @Test
    fun startSimulation_relaysConfigAndStartToTheFocusedRocketOnABaseStationLink() = runTest {
        // #1089 item 3: iOS wrapped cmd 5 and cmd 6 for the focused rocket;
        // Android sent them bare and let the BS pick the target.  Same form
        // now — and the focus is read once, so a focus change inside the gap
        // cannot send the config to one rocket and the start to another.
        val h = startedSession(type = BleDeviceType.BASE_STATION, focusSeed = 3) {
            configIdentityJson = null
        }
        advanceTimeBy(1000)
        runCurrent()
        val cfg = Commands.simConfig(massGrams = 500f, thrustN = 40f, burnTimeS = 1.5f, descentRateMps = 5f)
        val job = h.session.startSimulation(cfg, gapMs = 1000)
        runCurrent()
        assertContentEquals(Commands.relayToRocket(3, cfg), h.fw.commandFrames.last())
        assertFalse(h.session.simLaunched.value, "launched is marked with the start, not the config")
        assertFalse(job.isCompleted)
        advanceTimeBy(1000)
        runCurrent()
        assertContentEquals(
            Commands.relayToRocket(3, Commands.bare(BleCommandId.SIM_START)),
            h.fw.commandFrames.last(),
        )
        assertTrue(h.session.simLaunched.value)
        assertTrue(job.isCompleted)
    }

    @Test
    fun startSimulation_sendsBareOnADirectRocketLink() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        val cfg = Commands.simConfig(massGrams = 500f, thrustN = 40f, burnTimeS = 1.5f, descentRateMps = 5f)
        val before = h.fw.commandFrames.size
        h.session.startSimulation(cfg, gapMs = 300)
        runCurrent()
        assertContentEquals(cfg, h.fw.commandFrames.last())
        advanceTimeBy(300)
        runCurrent()
        assertContentEquals(Commands.bare(BleCommandId.SIM_START), h.fw.commandFrames.last())
        assertEquals(before + 2, h.fw.commandFrames.size, "config and start, nothing else")
        assertTrue(h.session.simLaunched.value)
    }

    @Test
    fun stopSimulation_sendsBareOnADirectRocketLink() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        h.session.markSimLaunched()
        h.session.stopSimulation()
        runCurrent()
        assertContentEquals(Commands.bare(BleCommandId.SIM_STOP), h.fw.commandFrames.last())
    }

    // ── Whether a relayed order was taken (#2157 T11-S5) ──────────────────

    private fun Harness.hears(fs: Int, rid: Int = 1) =
        fw.emitTelemetryJson("""{"rid":$rid,"run":"Board A","st":"PRELAUNCH","fs":$fs}""")

    private fun Harness.order(kind: RelayOrder.Kind) = session.relayOrders.value[kind]?.outcome

    @Test
    fun aRelayedOrder_isAnsweredByTheRocketsNextFrame() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) { configIdentityJson = null }
        runCurrent()
        h.hears(fs = 16)
        runCurrent()
        h.session.noteRelayOrder(RelayOrder.Kind.ROCKET_LOG, on = true)
        runCurrent()
        h.hears(fs = 16)
        runCurrent()
        assertEquals(RelayOrder.Outcome.WAITING, h.order(RelayOrder.Kind.ROCKET_LOG), "a frame from before the order")
        h.hears(fs = 16 or 64)
        runCurrent()
        assertTrue(h.session.relayOrders.value.isEmpty())

        // Silence, until the rocket is heard again: still recording, then not.
        h.session.noteRelayOrder(RelayOrder.Kind.ROCKET_LOG, on = false)
        advanceTimeBy(11_000)
        runCurrent()
        assertEquals(RelayOrder.Outcome.NO_ANSWER, h.order(RelayOrder.Kind.ROCKET_LOG))
        h.hears(fs = 16 or 64)
        runCurrent()
        assertEquals(RelayOrder.Outcome.NOT_DONE, h.order(RelayOrder.Kind.ROCKET_LOG))
        h.hears(fs = 16)
        runCurrent()
        assertTrue(h.session.relayOrders.value.isEmpty(), "late is still done")
    }

    /** The banner of a simulation the rocket never started must not stay up. */
    @Test
    fun aSimulationTheRocketDidNotTake_isNotSaidToRun() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) { configIdentityJson = null }
        runCurrent()
        h.hears(fs = 16)
        advanceTimeBy(1000)
        runCurrent()
        val cfg = Commands.simConfig(massGrams = 500f, thrustN = 40f, burnTimeS = 1.5f, descentRateMps = 5f)
        h.session.startSimulation(cfg, gapMs = 0)
        runCurrent()
        assertTrue(h.session.simLaunched.value)
        assertEquals(RelayOrder.Outcome.WAITING, h.order(RelayOrder.Kind.SIMULATION))
        advanceTimeBy(11_000)
        runCurrent()
        assertFalse(h.session.simLaunched.value)
        assertEquals(RelayOrder.Outcome.NO_ANSWER, h.order(RelayOrder.Kind.SIMULATION))
        h.hears(fs = 16 or 256)
        runCurrent()
        assertTrue(h.session.relayOrders.value.isEmpty(), "it did start, only late")

        h.session.stopSimulation()
        advanceTimeBy(11_000)
        runCurrent()
        assertEquals(
            "No answer from the rocket. Press Stop again.",
            h.session.relayOrders.value[RelayOrder.Kind.SIMULATION]?.line?.text,
        )
        h.session.forgetRelayOrder(RelayOrder.Kind.SIMULATION)
        runCurrent()
        assertTrue(h.session.relayOrders.value.isEmpty())
    }

    /** The answer would stand under another rocket's buttons. */
    @Test
    fun anotherRocketOnScreen_dropsTheOrder() = runTest {
        val h = startedSession(type = BleDeviceType.BASE_STATION) { configIdentityJson = null }
        runCurrent()
        h.hears(fs = 16)
        h.hears(fs = 16, rid = 2)
        runCurrent()
        h.session.noteRelayOrder(RelayOrder.Kind.CAMERA, on = true)
        runCurrent()
        assertEquals(1, h.session.relayOrders.value.size)
        h.session.setFocusRocket(2)
        runCurrent()
        assertTrue(h.session.relayOrders.value.isEmpty())
    }

    /** On its own link the frames answer at once, and nothing waits. */
    @Test
    fun nothingIsWatchedOnADirectLink() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        h.session.stopSimulation()
        h.session.noteRelayOrder(RelayOrder.Kind.ROCKET_LOG, on = true)
        runCurrent()
        assertTrue(h.session.relayOrders.value.isEmpty())
    }

    @Test
    fun simLatch_advancesOnRelayedFramesToo() = runTest {
        // #1061: the latch sat below the relayed-path return, so on a BS link
        // it never advanced and the banner could not clear itself.
        val h = startedSession(type = BleDeviceType.BASE_STATION) { configIdentityJson = null }
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1)
        runCurrent()
        h.session.markSimLaunched()
        runCurrent()
        assertTrue(h.session.simLaunched.value)
        h.fw.emitTelemetry(state = "BOOST", sourceRocketId = 1)
        runCurrent()
        assertTrue(h.session.simLaunched.value, "still running")
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1)
        runCurrent()
        assertFalse(h.session.simLaunched.value, "sim over -> banner clears")
    }

    @Test
    fun groundTest_startsAndStops_andNeverOnABaseStationLink() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        h.session.setGroundTestActive(true)
        runCurrent()
        assertTrue(h.session.groundTestActive.value)
        assertContentEquals(Commands.bare(BleCommandId.GROUND_TEST_START), h.fw.commandFrames.last())
        h.session.setGroundTestActive(false)
        runCurrent()
        assertFalse(h.session.groundTestActive.value)
        assertContentEquals(Commands.bare(BleCommandId.GROUND_TEST_STOP), h.fw.commandFrames.last())

        // A BS link has no dispatch for 15/16 — refuse rather than send.
        val bs = startedSession(type = BleDeviceType.BASE_STATION) { configIdentityJson = null }
        advanceTimeBy(1000)
        runCurrent()
        val before = bs.fw.commandFrames.size
        bs.session.setGroundTestActive(true)
        runCurrent()
        assertFalse(bs.session.groundTestActive.value)
        assertEquals(before, bs.fw.commandFrames.size)
    }

    @Test
    fun groundTestFlag_dropsOnDisconnect() = runTest {
        // The FC keeps running its mix, but this app can no longer stop it —
        // so it must not keep offering to (#1084).
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        h.session.setGroundTestActive(true)
        runCurrent()
        assertTrue(h.session.groundTestActive.value)
        h.session.close()
        runCurrent()
        assertFalse(h.session.groundTestActive.value)
    }

    // ── Sim banner latch ─────────────────────────────────────────────────

    @Test
    fun simBanner_clearsOnlyAfterNonReadyThenReady() = runTest {
        val h = startedSession()
        runCurrent()
        h.session.markSimLaunched()
        runCurrent()
        assertTrue(h.session.simLaunched.value)

        // Still READY (sim not started on the FC yet) — banner stays.
        h.fw.emitTelemetry(state = "READY")
        runCurrent()
        assertTrue(h.session.simLaunched.value)

        h.fw.emitTelemetry(state = "BOOST")
        runCurrent()
        assertTrue(h.session.simLaunched.value)

        // Sim flight finished, FC back to READY → banner clears.
        h.fw.emitTelemetry(state = "READY")
        runCurrent()
        assertFalse(h.session.simLaunched.value)
    }

    // ── Mag-cal frames: SharedFlow, never conflated ──────────────────────

    @Test
    fun magCalFrames_everyLadderFrameDelivered() = runTest {
        val h = startedSession {
            magCalLadder = listOf(
                magCalStatusFrame(subType = 1, sampleCount = 10),
                magCalStatusFrame(subType = 1, sampleCount = 20),
                magCalStatusFrame(subType = 2, sampleCount = 30),
            )
        }
        runCurrent()
        val seen = mutableListOf<MagCalStatus>()
        backgroundScope.launch { h.session.magCalFrames.collect { seen += it } }
        runCurrent()
        h.session.sendBareCommand(BleCommandId.MAG_CAL_START_OC)
        runCurrent()
        // All three frames observed IN ORDER — a StateFlow would have
        // conflated the two SAMPLING heartbeats away.
        assertEquals(listOf(10, 20, 30), seen.map { it.sampleCount })
        assertEquals(MagCalSubType.REVIEW, h.session.magCalStatus.value?.subType)
    }

    // ── Frequency scan ───────────────────────────────────────────────────

    @Test
    fun frequencyScan_resultClearsSpinner_wedgeTimeoutAt75s() = runTest {
        val h = startedSession {
            scanResponse = scanFrame(902.0f, 500.0f, listOf(-120, -95, -110))
            scanReplyDelayMs = 10_000
        }
        runCurrent()
        h.session.startFrequencyScan(902.0f, 928.0f, 500, 10)
        runCurrent()
        assertTrue(h.session.isScanning.value)
        advanceTimeBy(10_000)
        runCurrent()
        assertFalse(h.session.isScanning.value)
        assertEquals(3, h.session.scanSamples.value.size)
        assertEquals(-95, h.session.scanSamples.value[1].rssiDbm)

        // Lost result: #385 wedge timeout clears the spinner at 75 s.
        h.fw.scanResponse = null
        h.session.startFrequencyScan(902.0f, 928.0f, 500, 10)
        runCurrent()
        assertTrue(h.session.isScanning.value)
        advanceTimeBy(74_999)
        runCurrent()
        assertTrue(h.session.isScanning.value)
        advanceTimeBy(1)
        runCurrent()
        assertFalse(h.session.isScanning.value)
    }

    // ── Frequency Scan: apply the picked channel (cmd 10) ───────────────

    /** A base station with its readback in and a rocket heard just now. */
    private fun TestScope.liveBaseStation(): Harness {
        // The identity readback is what makes a session a base station.
        val h = startedSession(type = BleDeviceType.BASE_STATION) {
            configIdentityJson =
                """{"type":"config_identity","uid":"b5","un":"BS","nid":1,"dt":"B"}"""
        }
        advanceTimeBy(1000)
        runCurrent()
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas")
        runCurrent()
        return h
    }

    @Test
    fun autoApplyFrequency_sendsOneCmd10_withThePickAndTheCurrentModulation() = runTest {
        // iOS ScanChannelPickTests.test_apply_sends_one_cmd10_with_the_pick_and_the_current_modulation.
        val h = liveBaseStation()
        assertNull(h.session.loraApplyRefusal())
        val before = h.fw.commandFrames.size
        assertTrue(h.session.autoApplyFrequency(920.5f))
        runCurrent()
        val sent = h.fw.commandFrames.drop(before)
        assertEquals(1, sent.size)
        // Default readback: BW250 SF8 CR5 17 dBm, all kept.
        assertContentEquals(Commands.loraConfig(920.5f, 250f, 8, 5, 17), sent.single())
        // "Sent", not "applied": the readback after the commit is the truth.
        assertEquals(915.0f, h.session.rocketConfig.value?.loraFreqMHz)
    }

    /** iOS ScanChannelPickTests.test_a_move_is_over_when_the_base_station_reports_the_new_channel. */
    @Test
    fun frequencyMove_isOverWhenTheBaseStationReportsTheNewChannel() = runTest {
        val h = liveBaseStation()
        h.fw.loraMoveMs = 5_000
        assertTrue(h.session.autoApplyFrequency(920.5f))
        advanceTimeBy(4_000)
        runCurrent()
        h.fw.emitTelemetryJson(h.fw.configJson!!)
        runCurrent()
        assertEquals("Applying 920.50 MHz…", h.session.frequencyMove.value?.text(915f), "the old channel is no answer yet")
        advanceTimeBy(1_001)
        runCurrent()
        assertNull(h.session.frequencyMove.value)
        assertEquals(920.5f, h.session.rocketConfig.value?.loraFreqMHz)

        // The rocket does not follow: it says so, until the next try. The
        // first move's time is not the second one's.
        h.fw.loraMoveMs = null
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas")
        runCurrent()
        assertTrue(h.session.autoApplyFrequency(925f))
        advanceTimeBy(DeviceSession.FREQUENCY_MOVE_TIMEOUT_MS - 1)
        runCurrent()
        assertEquals(false, h.session.frequencyMove.value?.failed)
        advanceTimeBy(2)
        runCurrent()
        assertEquals(
            "Not switched: still on 920.50 MHz. Check that the rocket is on and in range, then try again.",
            h.session.frequencyMove.value?.text(h.session.rocketConfig.value?.loraFreqMHz),
        )
        h.fw.emitTelemetry(state = "READY", sourceRocketId = 1, sourceUnitName = "Atlas")
        runCurrent()
        assertTrue(h.session.autoApplyFrequency(926f))
        assertEquals(DeviceSession.FrequencyMove(926f), h.session.frequencyMove.value)
    }

    // ── Hopping power (cmd 18, decided 2026-12-11) ──────────────────────

    @Test
    fun autoApplyHopTxPower_sendsCmd18_andTheReadbackShowsThePick() = runTest {
        // iOS LoraRegionTests.testHopPowerSendsCmd18.
        val h = liveBaseStation()
        fun hopFrames() = h.fw.commandFrames.filter { (it[0].toInt() and 0xFF) == BleCommandId.HOP_TX_POWER_BS }
        // Firmware without the hopping power: refused, nothing sent.
        assertFalse(h.session.autoApplyHopTxPower(18))
        runCurrent()
        assertTrue(hopFrames().isEmpty())

        h.fw.configJson = FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") + ""","lhp":22,"lhpa":true}"""
        h.fw.emitTelemetryJson(h.fw.configJson!!)
        runCurrent()
        assertEquals(22, h.session.rocketConfig.value?.loraHopTxPower)
        assertEquals(true, h.session.rocketConfig.value?.loraHopTxAuto)

        assertTrue(h.session.autoApplyHopTxPower(-9))
        assertEquals(-9, h.session.rocketConfig.value?.loraHopTxPower, "shown at once, as iOS (#2035)")
        runCurrent()
        assertEquals(listOf(listOf(18, 0xF7)), hopFrames().map { f -> f.map { it.toInt() and 0xFF } })
        assertContentEquals(Commands.loraHopTxPower(-9), hopFrames().single())
        assertEquals(-9, h.session.rocketConfig.value?.loraHopTxPower, "the base station's readback")
        assertEquals(false, h.session.rocketConfig.value?.loraHopTxAuto)
        assertEquals(17, h.session.rocketConfig.value?.loraTxPower, "the Fixed Channel power is untouched")
    }

    @Test
    fun autoApplyHopTxPower_refusesWhenNoRocketWasHeard() = runTest {
        val h = liveBaseStation()
        h.fw.configJson = FakeFirmware.DEFAULT_CONFIG_JSON.removeSuffix("}") + ""","lhp":22,"lhpa":true}"""
        h.fw.emitTelemetryJson(h.fw.configJson!!)
        advanceTimeBy(LoraAutoApply.MAX_BEACON_AGE_MS + 1)
        runCurrent()
        assertEquals(LoraApplyRefusal.NO_ROCKET_PRESENT, h.session.loraApplyRefusal())
        assertFalse(h.session.autoApplyHopTxPower(18))
        runCurrent()
        assertTrue(h.fw.commandFrames.none { (it[0].toInt() and 0xFF) == BleCommandId.HOP_TX_POWER_BS })
    }

    @Test
    fun autoApplyFrequency_refusesAChannelThatLeavesTheBand() = runTest {
        // The screen never offers these, but the base station does not
        // range-check cmd 10, so the send path refuses them too.
        val h = liveBaseStation()
        val before = h.fw.commandFrames.size
        for (f in listOf(902.0f, 927.9f, 928.0f, 868.0f, Float.NaN)) {
            assertFalse(h.session.autoApplyFrequency(f), "$f")
        }
        runCurrent()
        assertEquals(before, h.fw.commandFrames.size)
    }

    @Test
    fun autoApplyFrequency_refusesWhenNoRocketWasHeard() = runTest {
        val h = liveBaseStation()
        advanceTimeBy(LoraAutoApply.MAX_BEACON_AGE_MS + 1)
        runCurrent()
        // Ignore the connect-time traffic that lands while the clock runs.
        val before = h.fw.commandFrames.count { it[0].toInt() == BleCommandId.LORA_CONFIG }
        assertEquals(LoraApplyRefusal.NO_ROCKET_PRESENT, h.session.loraApplyRefusal())
        assertFalse(h.session.autoApplyFrequency(920.5f))
        runCurrent()
        assertEquals(before, h.fw.commandFrames.count { it[0].toInt() == BleCommandId.LORA_CONFIG })
    }

    @Test
    fun autoApplyFrequency_refusesOnARocketLink() = runTest {
        val h = startedSession(type = BleDeviceType.ROCKET)
        advanceTimeBy(1000)
        runCurrent()
        assertEquals(LoraApplyRefusal.NOT_BASE_STATION, h.session.loraApplyRefusal())
        assertFalse(h.session.autoApplyFrequency(920.5f))
        runCurrent()
        assertTrue(h.fw.commandFrames.none { it[0].toInt() == BleCommandId.LORA_CONFIG })
    }

    // ── #435 flight stabilization echo round-trip ────────────────────────────────────

    @Test
    fun flightStabilizationPoint_confirmedViaEchoRoundTrip() = runTest {
        val h = startedSession { echoSeq = 5 }
        advanceTimeBy(1000)
        runCurrent()
        // Connect-time echo push seeds the baseline.
        assertEquals(5, h.session.flightStabilizationEcho.value?.seq)

        val verdict = async {
            h.session.sendFlightStabilizationPointConfirming(37.123456, -122.654321, 150f)
        }
        runCurrent()
        assertEquals(FlightStabilizationSendFlow.Verdict.Confirmed, verdict.await())
        assertEquals(6, h.session.flightStabilizationEcho.value?.seq)
        assertEquals(1, h.session.flightStabilizationEcho.value?.lastRc)
    }

    @Test
    fun flightStabilizationPoint_rejectIsProvisional_settlesFailedAtTimeout() = runTest {
        val h = startedSession { echoSeq = 5 }
        advanceTimeBy(1000)
        runCurrent()
        h.fw.flightStabilizationRc = 2   // GUID_RC_REJ_RADIUS

        val verdict = async {
            h.session.sendFlightStabilizationPointConfirming(37.0, -122.0, 150f)
        }
        runCurrent()
        // The reject frame arrived but is only PROVISIONAL (an interleaved
        // cmd-65 apply could carry a stale rc) — no verdict before timeout.
        assertFalse(verdict.isCompleted)
        advanceTimeBy(6_000)
        runCurrent()
        val failed = assertIs<FlightStabilizationSendFlow.Verdict.Failed>(verdict.await())
        assertTrue(failed.message.contains("100 m"), failed.message)
    }

    // ── Disconnect wipe ──────────────────────────────────────────────────

    @Test
    fun disconnect_wipesExactlyWhatIosWipes() = runTest {
        val h = startedSession {
            repeat(3) { deviceFiles += FakeFirmware.FakeFile("flight_$it.bin", ByteArray(10)) }
        }
        advanceTimeBy(1000)
        runCurrent()
        // Populate everything on the wipe list (and some keep-list state).
        h.fw.emitTelemetry(state = "BOOST")
        h.fw.emitFileOpsFrame(h.fw.magCalStatusFrame(subType = 2, sampleCount = 40))
        runCurrent()
        h.session.markSimLaunched()
        h.session.beginPowerOn()
        h.session.requestFileList(0)
        h.session.sendPyroContTest(3)
        advanceTimeBy(500)
        runCurrent()
        advanceTimeBy(1500)   // an RSSI tick populates connectedRssi
        runCurrent()

        assertNotNull(h.session.rocketConfig.value)
        assertNotNull(h.session.magCalStatus.value)
        assertNotNull(h.session.flightStabilizationEcho.value)
        assertEquals(3, h.session.files.value.size)
        assertEquals(-50, h.session.connectedRssi.value)
        assertTrue(h.session.hasReceivedTelemetry.value)

        h.fw.fireDisconnect()
        runCurrent()

        // Wiped (iOS onDisconnect list):
        assertFalse(h.session.isConnected.value)
        assertTrue(h.session.files.value.isEmpty())
        assertEquals(0, h.session.currentPage.value)
        assertFalse(h.session.hasMoreFiles.value)
        assertFalse(h.session.simLaunched.value)
        assertFalse(h.session.poweringOn.value)
        assertNull(h.session.rocketConfig.value)
        assertTrue(h.session.contTestPendingUntil.value.isEmpty())
        assertNull(h.session.magCalStatus.value)
        assertNull(h.session.sensorCalStatus.value)
        assertNull(h.session.flightStabilizationEcho.value)
        assertFalse(h.session.hasReceivedTelemetry.value)
        assertNull(h.session.connectedRssi.value)

        // NOT wiped (iOS keeps these on the instance):
        assertEquals("BOOST", h.session.telemetry.value.state)
        assertEquals("a1b2c3d4", h.session.identity.value.unitId)
        assertEquals("Atlas", h.session.identity.value.unitName)

        // The RSSI ticker is stopped — no further polls after disconnect.
        val rssiOps = h.fw.ops.count { it == "rssi" }
        advanceTimeBy(10_000)
        runCurrent()
        assertEquals(rssiOps, h.fw.ops.count { it == "rssi" })
    }

    /**
     * #1600 phase 5: the 0xD0 status lands in padCalStatus frame by frame and
     * goes on disconnect — "a 0xD0 frame since it connected" is what picks
     * command 75 over 21, and the next connection may be a reflashed rocket.
     */
    @Test
    fun padCalStatus_tracksTheLatestFrame_andIsWipedOnDisconnect() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        assertNull(h.session.padCalStatus.value)

        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(calState = 1, calProgress = 40))
        runCurrent()
        assertEquals(PadCalState.RUNNING, h.session.padCalStatus.value?.calState)
        assertEquals(40, h.session.padCalStatus.value?.calProgress)
        h.fw.emitFileOpsFrame(
            h.fw.padCalStatusFrame(calState = 2, calProgress = 100, calGravityMg = 1003),
        )
        runCurrent()
        assertEquals(PadCalState.DONE, h.session.padCalStatus.value?.calState)
        assertEquals(1003, h.session.padCalStatus.value?.calGravityMg)

        // One byte short: dropped, and not read as a file list either.
        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(calState = 3).copyOf(40))
        runCurrent()
        assertEquals(PadCalState.DONE, h.session.padCalStatus.value?.calState)
        assertTrue(h.session.files.value.isEmpty())

        h.fw.fireDisconnect()
        runCurrent()
        assertNull(h.session.padCalStatus.value)
    }

    /** [marker] then a GNSSSatData record: one GPS entry a C/N0. */
    private fun satFrame(marker: Int, vararg cno: Int): ByteArray {
        val f = ByteArray(1 + 10 + 6 * cno.size)
        f[0] = marker.toByte()
        f[9] = cno.size.toByte()    // num_svs
        f[10] = cno.size.toByte()   // num_blocks
        cno.forEachIndexed { i, c ->
            val at = 11 + 6 * i
            f[at + 1] = (i + 1).toByte()   // svId: G01, G02, ...
            f[at + 2] = c.toByte()
            f[at + 3] = (-128).toByte()    // no place
            f[at + 4] = 0xFF.toByte()
        }
        return f
    }

    /**
     * The GNSS page's bars: 0xD3 fills gnssSignals and 0xD4, a raw receiver's
     * L5 band, gnssSignalsL5; neither touches the other or the file list,
     * and a disconnect wipes both.
     */
    @Test
    fun gnssSatRecords_eachBandItsOwnHistory_wipedOnDisconnect() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        assertFalse(h.session.gnssSignals.value.hasReport)
        assertFalse(h.session.gnssSignalsL5.value.hasReport)

        h.fw.emitFileOpsFrame(satFrame(0xD3, 44, 41, 38))
        runCurrent()
        assertEquals(3, h.session.gnssSignals.value.trackedNow)
        assertFalse(h.session.gnssSignalsL5.value.hasReport)

        h.fw.emitFileOpsFrame(satFrame(0xD4, 40))
        runCurrent()
        assertEquals(3, h.session.gnssSignals.value.trackedNow)
        assertEquals(1, h.session.gnssSignalsL5.value.trackedNow)
        assertTrue(h.session.files.value.isEmpty())

        h.fw.fireDisconnect()
        runCurrent()
        assertFalse(h.session.gnssSignals.value.hasReport)
        assertFalse(h.session.gnssSignalsL5.value.hasReport)
    }

    // ── The broadcast ionosphere on its own (command 84) ─────────────────

    /** A phone holding [held], whose network never answers. */
    private fun TestScope.phone(held: Klobuchar?): IonosphereSource {
        val cache = IonosphereCache(
            java.io.File(java.nio.file.Files.createTempDirectory("iono").toFile(), "klobuchar.json"),
        )
        held?.let { cache.store(IonosphereCache.Entry(it, 1L)) }
        return IonosphereSource(backgroundScope, cache, fetch = { null }, clock = { currentTime })
    }

    private val phoneSet = Klobuchar(listOf(21, 0, -2, 0, 60, -1, -4, 3), 17082)

    private fun FakeFirmware.ionoSends() =
        commandFrames.filter { (it[0].toInt() and 0xFF) == BleCommandId.IONO_SET }

    /**
     * A rocket whose 0xD0 status shows an older stored set gets the phone's,
     * once on this connection: no screen, no calibration (iOS
     * IonosphereOfferTests).
     */
    @Test
    fun ionosphere_aRocketShowingAnOlderSetGetsThePhonesOnce() = runTest {
        val h = startedSession(ionosphere = phone(phoneSet))
        advanceTimeBy(1000)
        runCurrent()
        assertTrue(h.fw.ionoSends().isEmpty(), "nothing before the rocket says what it holds")

        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(ionoGpsDay = 17070))
        runCurrent()
        assertEquals(1, h.fw.ionoSends().size)
        assertContentEquals(Commands.ionosphere(phoneSet), h.fw.ionoSends().single())

        // The next frames, the stored day unchanged (a refusal, or firmware
        // from before command 84): not sent again.
        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(ionoGpsDay = 17070))
        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(ionoGpsDay = 17070))
        runCurrent()
        assertEquals(1, h.fw.ionoSends().size)
        assertTrue(
            h.fw.commandFrames.none { (it[0].toInt() and 0xFF) == BleCommandId.PAD_CAL_RUN },
            "and no calibration",
        )
    }

    @Test
    fun ionosphere_aRocketWithTheSameOrANewerSetGetsNothing() = runTest {
        val h = startedSession(ionosphere = phone(phoneSet))
        advanceTimeBy(1000)
        runCurrent()
        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(ionoGpsDay = 17082))
        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(ionoGpsDay = 17090))
        runCurrent()
        assertTrue(h.fw.ionoSends().isEmpty())
    }

    @Test
    fun ionosphere_aPhoneWithNoSetSendsNothing() = runTest {
        val h = startedSession(ionosphere = phone(null))
        advanceTimeBy(1000)
        runCurrent()
        h.fw.emitFileOpsFrame(h.fw.padCalStatusFrame(ionoGpsDay = 0))
        runCurrent()
        assertTrue(h.fw.ionoSends().isEmpty())
    }

    // ── #634 bulk delete ─────────────────────────────────────────────────

    @Test
    fun deleteFiles_issuesEveryDeleteInOrderAndStripsThemLocally() = runTest {
        val h = startedSession {
            repeat(5) { i ->
                deviceFiles += FakeFirmware.FakeFile("flight_$i.bin", ByteArray(64))
            }
        }
        advanceTimeBy(1_200); runCurrent()
        h.session.requestFileList(0)
        advanceTimeBy(500); runCurrent()
        val listed = h.session.files.value.map { it.name }
        assertTrue(listed.size >= 3, "need a populated list to delete from, got $listed")

        val doomed = listOf(listed[0], listed[2])
        h.session.deleteFiles(doomed)
        advanceTimeBy(2_000); runCurrent()

        // Every name went out as its own cmd 3, in the order given — one
        // coroutine feeding the op queue, not N racing ones.
        val deletes = h.fw.commandFrames
            .filter { it[0].toInt() == BleCommandId.FILE_DELETE }
            .map { String(it.copyOfRange(1, it.size), Charsets.UTF_8) }
        assertEquals(doomed, deletes)

        // ...and the list is optimistically stripped of exactly those.
        val left = h.session.files.value.map { it.name }
        for (name in doomed) assertFalse(name in left, "$name still listed after delete")
        assertEquals(listed.size - doomed.size, left.size)
    }

    @Test
    fun deleteFiles_emptyListIsANoOp() = runTest {
        val h = startedSession()
        advanceTimeBy(1_200); runCurrent()
        val before = h.fw.commandFrames.count { it[0].toInt() == BleCommandId.FILE_DELETE }
        h.session.deleteFiles(emptyList())
        advanceTimeBy(500); runCurrent()
        assertEquals(
            before,
            h.fw.commandFrames.count { it[0].toInt() == BleCommandId.FILE_DELETE },
        )
    }

    // ── #1629: the six-face accelerometer calibration ────────────────────

    private fun Harness.sentSince(before: Int): List<Int> =
        fw.commandFrames.drop(before).map { it[0].toInt() and 0xFF }

    private val storedOffset = listOf(0.0412f, -0.0273f, 0.0156f)

    /** A 0xD1 frame from a board holding [storedOffset], its last window in [state]. */
    private fun FakeFirmware.accelFrame(
        state: Int,
        mean: List<Float> = listOf(0f, 0f, 9.81f),
        n: Int = 2880,
    ): ByteArray = accelCalStatusFrame(
        flags = AccelCalStatus.FLAG_STORED or AccelCalStatus.FLAG_APPLIED,
        faceState = state,
        offset = storedOffset,
        faceMean = mean,
        faceSd = listOf(0.012f, 0.013f, 0.014f),
        faceN = n,
    )

    @Test
    fun accelCalStatus_keepsEveryFrame_andIsWipedOnDisconnect() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        assertNull(h.session.accelCalStatus.value)
        val seen = mutableListOf<AccelCalStatus>()
        backgroundScope.launch { h.session.accelCalFrames.collect { seen += it } }
        runCurrent()

        val frame = h.fw.accelFrame(state = 2)
        h.fw.emitFileOpsFrame(frame)
        h.fw.emitFileOpsFrame(frame)   // byte-identical, as two refusals or a read-back can be
        runCurrent()
        assertEquals(2, seen.size, "every frame, equal ones included")
        val s = assertNotNull(h.session.accelCalStatus.value)
        assertTrue(s.stored)
        assertEquals(storedOffset, s.offset)

        // One byte short: dropped, and not read as a file list either.
        h.fw.emitFileOpsFrame(frame.copyOf(40))
        runCurrent()
        assertEquals(2, seen.size)
        assertTrue(h.session.files.value.isEmpty())

        h.fw.fireDisconnect()
        runCurrent()
        assertNull(h.session.accelCalStatus.value)
    }

    @Test
    fun measureAccelFace_ignoresAStaleDoneUntilItsOwnMeasuring() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        var opened = 0
        val before = h.fw.commandFrames.size
        val run = async { h.session.measureAccelFace(onWindowOpen = { opened++ }) }
        runCurrent()
        assertEquals(listOf(BleCommandId.ACC_FACE_MEASURE), h.sentSince(before))
        assertEquals(1, h.fw.commandFrames.last().size, "78 carries no payload")

        // A late answer to an earlier 77 carries the previous window's DONE.
        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 2, mean = listOf(0f, 0f, 9.81f)))
        runCurrent()
        assertFalse(run.isCompleted, "a DONE before this window's MEASURING is not this face")
        assertEquals(0, opened)

        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 1, mean = listOf(0f, 0f, 0f), n = 0))
        runCurrent()
        assertEquals(1, opened, "the hold-still clock starts at the MEASURING")
        assertFalse(run.isCompleted)

        advanceTimeBy(3_000)
        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 2, mean = listOf(-9.79f, 0.1f, 0.05f)))
        runCurrent()
        val m = assertIs<AccelSixFace.Measurement.Finished>(run.await())
        assertEquals(listOf(-9.79f, 0.1f, 0.05f), m.window.faceMean)
        assertEquals(1, opened)
        assertEquals(listOf(BleCommandId.ACC_FACE_MEASURE), h.sentSince(before), "one 78, nothing else")
    }

    @Test
    fun measureAccelFace_aFailedWithNoSamplesInPlaceOfMeasuringIsARefusal() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        var opened = false
        val run = async { h.session.measureAccelFace(onWindowOpen = { opened = true }) }
        runCurrent()
        advanceTimeBy(400)
        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 3, mean = listOf(0f, 0f, 0f), n = 0))
        runCurrent()
        val r = assertIs<AccelSixFace.Measurement.Refused>(run.await())
        assertEquals(0, r.status.faceN)
        assertFalse(opened)
    }

    @Test
    fun measureAccelFace_noAnswerTimesOut_andWithoutALinkSendsNothing() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        val run = async { h.session.measureAccelFace() }
        runCurrent()
        // The MEASURING alone does not settle it.
        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 1, n = 0))
        advanceTimeBy(AccelSixFace.FACE_TIMEOUT_MS - 1)
        runCurrent()
        assertFalse(run.isCompleted)
        advanceTimeBy(1)
        runCurrent()
        assertSame(AccelSixFace.Measurement.NoAnswer, run.await())

        h.fw.fireDisconnect()
        runCurrent()
        val before = h.fw.commandFrames.size
        assertSame(AccelSixFace.Measurement.NotConnected, h.session.measureAccelFace())
        runCurrent()
        assertEquals(before, h.fw.commandFrames.size)
    }

    /**
     * The script's write_offset: 76, its answer, and only then the 77 whose
     * answer is the read-back.
     */
    @Test
    fun applyAccelCal_waitsForTheAnswerThenReadsBack() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        val before = h.fw.commandFrames.size
        val run = async { h.session.applyAccelCal(storedOffset[0], storedOffset[1], storedOffset[2]) }
        runCurrent()
        assertContentEquals(
            Commands.accelCalApply(storedOffset[0], storedOffset[1], storedOffset[2]),
            h.fw.commandFrames.last(),
        )
        advanceTimeBy(5_000)
        runCurrent()
        assertEquals(listOf(BleCommandId.ACC_CAL_APPLY), h.sentSince(before), "no read-back before the answer")

        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 0))
        runCurrent()
        assertEquals(listOf(BleCommandId.ACC_CAL_APPLY, BleCommandId.ACC_CAL_READ), h.sentSince(before))
        assertFalse(run.isCompleted)
        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 0))   // byte-identical: the read-back
        runCurrent()
        val a = run.await()
        assertNotNull(a.answer)
        assertNotNull(a.readBack)
        assertTrue(AccelSixFace.savedAsSent(storedOffset, a.final))
    }

    @Test
    fun applyAccelCal_aWriteRefusedInFlightIsStillReadBack() = runTest {
        // The flight computer answers nothing to a 76 it refuses in flight or
        // after landing; the 77 goes after 8 s anyway, and shows what it kept.
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        val before = h.fw.commandFrames.size
        val run = async { h.session.applyAccelCal(0f, 0f, 0f) }
        runCurrent()
        advanceTimeBy(AccelSixFace.APPLY_TIMEOUT_MS - 1)
        runCurrent()
        assertEquals(listOf(BleCommandId.ACC_CAL_APPLY), h.sentSince(before))
        advanceTimeBy(1)
        runCurrent()
        assertEquals(listOf(BleCommandId.ACC_CAL_APPLY, BleCommandId.ACC_CAL_READ), h.sentSince(before))
        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 0))
        runCurrent()
        val a = run.await()
        assertNull(a.answer)
        assertFalse(AccelSixFace.cleared(a.final), "the stored offset is still there")
    }

    /**
     * The rocket's own link: telemetry without "imo", the mounting in the
     * "imu_orient" message.  The live face follows the message's code, and
     * waits once the link is gone (the telemetry mirror outlives it).
     */
    @Test
    fun accelLiveFace_onADirectLink_followsTheImuOrientMessage_andWaitsOffline() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        assertSame(AccelSixFace.LiveFace.Waiting, h.session.accelLiveFace.first())

        // +Z toward the nose, the pad auto-detect's snap; gravity along the nose.
        h.fw.emitTelemetryJson("""{"type":"imu_orient","code":16,"mode":2,"name":"+Z","set":255}""")
        h.fw.emitTelemetryJson("""{"st":"READY","fs":16,"lx":9.8,"ly":0.0,"lz":0.0}""")
        runCurrent()
        assertEquals(16, h.session.imuOrientationCode.value)
        val on = assertIs<AccelSixFace.LiveFace.On>(h.session.accelLiveFace.first())
        assertEquals(AccelSixFace.Face.Z_UP, on.face)

        // Re-racked to the identity: the same board face now reads along rocket +Z.
        h.fw.emitTelemetryJson("""{"type":"imu_orient","code":0,"mode":2,"name":"+X","set":255}""")
        h.fw.emitTelemetryJson("""{"st":"READY","fs":16,"lx":0.0,"ly":0.0,"lz":9.8}""")
        runCurrent()
        assertEquals(AccelSixFace.Face.Z_UP, h.session.accelLiveFace.first().face)

        // Auto-exact (mode 3), as the user's Beetle reports a face a few
        // degrees off square: the face from the code, no tilt.
        h.fw.emitTelemetryJson("""{"type":"imu_orient","code":16,"mode":3,"name":"+Z","set":255}""")
        h.fw.emitTelemetryJson("""{"st":"READY","fs":16,"lx":9.8,"ly":0.0,"lz":0.0}""")
        runCurrent()
        assertEquals(AccelSixFace.LiveFace.OnNoTilt(AccelSixFace.Face.Z_UP), h.session.accelLiveFace.first())

        // An out computer that sends the rotation: a board in the +X +Z pose,
        // read straight up the nose, turned back through it to its angles.
        h.fw.emitTelemetryJson(
            """{"type":"imu_orient","code":0,"mode":3,"name":"+X","set":255,"q":[0.9239,0.0000,0.3827,0.0000]}""",
        )
        h.fw.emitTelemetryJson("""{"st":"READY","fs":16,"lx":9.8,"ly":0.0,"lz":0.0}""")
        runCurrent()
        val pose = assertIs<AccelSixFace.LiveFace.OnPose>(h.session.accelLiveFace.first())
        assertEquals(AccelSixFace.Pose.XZ, pose.reading.pose)
        assertEquals(45.0, pose.reading.upDeg[0], 0.01)
        // A message without it (the rotation is per message): as before.
        h.fw.emitTelemetryJson("""{"type":"imu_orient","code":0,"mode":3,"name":"+X","set":255}""")
        runCurrent()
        assertNull(h.session.imuOrientationQuat.value)
        assertEquals(AccelSixFace.LiveFace.OnNoTilt(AccelSixFace.Face.X_UP), h.session.accelLiveFace.first())

        h.fw.emitTelemetryJson(
            """{"type":"imu_orient","code":0,"mode":3,"name":"+X","set":255,"q":[0.9239,0.0000,0.3827,0.0000]}""",
        )
        runCurrent()
        h.fw.fireDisconnect()
        runCurrent()
        assertNull(h.session.imuOrientationQuat.value)
        assertNull(h.session.imuOrientationCode.value)
        assertSame(AccelSixFace.LiveFace.Waiting, h.session.accelLiveFace.first())
    }

    @Test
    fun readAccelCal_isTheNextFrame_orNullWhenNothingAnswers() = runTest {
        val h = startedSession()
        advanceTimeBy(1000)
        runCurrent()
        val run = async { h.session.readAccelCal() }
        runCurrent()
        assertContentEquals(byteArrayOf(BleCommandId.ACC_CAL_READ.toByte()), h.fw.commandFrames.last())
        h.fw.emitFileOpsFrame(h.fw.accelFrame(state = 0))
        runCurrent()
        assertEquals(storedOffset, run.await()?.offset)

        // Firmware older than the calibration never answers.
        val silent = async { h.session.readAccelCal() }
        runCurrent()
        advanceTimeBy(AccelSixFace.READ_TIMEOUT_MS)
        runCurrent()
        assertNull(silent.await())
    }
}
