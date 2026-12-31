package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.LeBuffer
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import java.security.MessageDigest
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * OTA state machine against a scripted `ota_status` stream (the Phase 8
 * exit criterion).  The firmware side is FakeFirmware: the test drives
 * every transition by hand, so each timeout, the rollback branch and the
 * survives-a-reconnect property are all pinned without a radio.
 */
class OtaSessionTest {

    private class Rig(
        val fw: FakeFirmware,
        val ota: OtaSession,
        val sessionRef: () -> DeviceSession?,
        val swapSession: (DeviceSession?) -> Unit,
    )

    private fun TestScope.rig(
        identityJson: String? =
            """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"v1-old"}""",
        /**
         * The FLIGHT computer's own version.  It rides a separate
         * `"type":"fc_identity"` message — the connected device's
         * config_identity "fw" is the OUT computer's and never moves on an
         * FC-only update — so an FC-targeted test that seeds the version into
         * identityJson leaves versionFor(targetIsFc=true) empty.
         */
        fcIdentityJson: String? = null,
    ): Rig {
        val fw = FakeFirmware(backgroundScope).apply {
            configIdentityJson = identityJson
            this.fcIdentityJson = fcIdentityJson
        }
        var session: DeviceSession? = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-R-Rocket",
            clock = { currentTime },
        )
        session!!.start()
        runCurrent()
        val ota = OtaSession(
            scope = backgroundScope,
            sessionLookup = { session },
            // Tie the #627 pacer's clock to virtual time, so a paced pump
            // is deterministic instead of reading ~0 elapsed forever.
            nanoTime = { currentTime * 1_000_000L },
        )
        return Rig(fw, ota, { session }, { session = it })
    }

    /** Deterministic image; 64 B is the firmware-plausibility floor. */
    private fun image(n: Int) = ByteArray(n) { (it % 251).toByte() }

    /**
     * A byte array EspImage.parse accepts, carrying [version] in its
     * `esp_app_desc_t` — the layout is documented on EspImage: image magic
     * 0xE9 at 0, app-desc magic 0xABCD5432 at 32, version[32] at 32+16.
     *
     * [image] above is deliberately NOT one of these: a file with no readable
     * descriptor is the fallback path, and the pre-#1337 tests exercise it.
     */
    private fun espImage(version: String, n: Int = 600): ByteArray {
        val b = ByteArray(n) { (it % 251).toByte() }
        b[0] = 0xE9.toByte()
        // app-desc magic, little endian
        b[32] = 0x32; b[33] = 0x54; b[34] = 0xCD.toByte(); b[35] = 0xAB.toByte()
        val v = version.toByteArray(Charsets.US_ASCII)
        require(v.size < 32) { "version must fit esp_app_desc_t.version[32]" }
        for (i in v.indices) b[48 + i] = v[i]
        b[48 + v.size] = 0
        return b
    }

    // ── Happy path ───────────────────────────────────────────────────────

    @Test
    fun fullFlow_beginChunksFinishRebootReconnect_verifies() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()          // identity readback lands
        val img = image(1500)

        r.ota.start(img)
        runCurrent()
        assertIs<OtaSession.State.Loading>(r.ota.state.value)

        // OTA_BEGIN went out with the right size + SHA.
        advanceTimeBy(100); runCurrent()
        val begin = r.fw.commandFrames.last { it[0].toInt() == BleCommandId.OTA_BEGIN }
        val b = LeBuffer(begin.copyOfRange(1, begin.size))
        assertEquals(0, b.u8(), "target byte: 0 = this device")
        assertEquals(1500L, b.u32())
        assertContentEquals(MessageDigest.getInstance("SHA-256").digest(img), b.bytes(32))

        // Firmware accepts; the pump runs.
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()

        // MTU 517 → chunk payload 517-3-7 = 507 → 1500 B = 3 chunks.
        assertEquals(3, r.fw.otaChunks.size)
        val offsets = r.fw.otaChunks.map { LeBuffer(it).u32() }
        assertEquals(listOf(0L, 507L, 1014L), offsets)
        // Last chunk carries isLast=1 and the tail length; others 0.
        val last = LeBuffer(r.fw.otaChunks.last())
        assertEquals(1014L, last.u32())
        assertEquals(486, last.u16())
        assertEquals(1, last.u8(), "isLast on the final chunk")
        assertEquals(0, LeBuffer(r.fw.otaChunks[0]).also { it.u32(); it.u16() }.u8())
        // Reassembled chunk payloads are the original image, in order.
        val rebuilt = r.fw.otaChunks.fold(ByteArray(0)) { acc, f ->
            acc + f.copyOfRange(Commands.OTA_CHUNK_HEADER_BYTES, f.size)
        }
        assertContentEquals(img, rebuilt)
        // Pump asked for a tighter interval and gave it back.
        assertEquals(listOf("high", "release"), r.fw.priorityCalls)

        // OTA_FINISH → ready_to_boot.
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)
        assertTrue(r.fw.commandFrames.any { it[0].toInt() == BleCommandId.OTA_FINISH })
        r.fw.emitOtaStatus("ready_to_boot", fw = "v2-new")
        advanceTimeBy(200); runCurrent()
        assertIs<OtaSession.State.Rebooting>(r.ota.state.value)
        // The one drop the fleet reconnects after on its own (owner's rule,
        // 2026-12-04): this flash's own reboot.
        assertTrue(r.ota.awaitsRebootReconnect)

        // Device drops, the fleet destroys the session, then rebuilds it —
        // the OTA flow must survive that swap (it never captured a session).
        r.swapSession(null)
        advanceTimeBy(300); runCurrent()
        val fresh = FakeFirmware(backgroundScope).apply {
            configIdentityJson =
                """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"v2-new"}"""
        }
        val newSession = DeviceSession(
            scope = backgroundScope, transport = fresh,
            connectedDeviceName = "TR-R-Rocket", clock = { currentTime },
        )
        newSession.start()
        r.swapSession(newSession)
        advanceTimeBy(1_500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Verified>(st)
        assertEquals("v2-new", st.newVersion)
        assertFalse(r.ota.awaitsRebootReconnect, "the run is over: the fleet stops reconnecting")
    }

    /**
     * The fleet reconnects a dropped board on its own only while an update
     * waits for that board's reboot. Before the reboot, a drop is a drop.
     */
    @Test
    fun awaitsRebootReconnect_isFalseBeforeTheReboot() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        assertFalse(r.ota.awaitsRebootReconnect, "idle")
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        assertFalse(r.ota.awaitsRebootReconnect, "a drop mid-begin is a drop")
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)
        assertFalse(r.ota.awaitsRebootReconnect, "a drop before ready_to_boot is a drop")
        r.ota.cancel()
    }

    // ── The next flash after a reconnect ─────────────────────────────────

    /**
     * 2026-10-16, a V9 updated over BLE: the out computer first, then the
     * flight computer. The OC's flash ends in its reboot, so the FC flash is
     * the first run on the session the fleet rebuilt. "Flash another" resets
     * the finished run, and the next one must go out over the NEW session and
     * land. Twin of the iOS OTASessionFlowTests case. That day's iOS bug was in
     * the screen, which kept the dead device and grayed out the Flash button; this
     * app's screen is handed `fleet.devices[id].session` on every recomposition.
     */
    @Test
    fun afterAReconnect_aNewlyPickedImageCanBeFlashed() = runTest {
        val r = rig(
            identityJson =
                """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"oc-v1"}""",
            fcIdentityJson = """{"type":"fc_identity","fc_fw":"fc-v1"}""",
        )
        advanceTimeBy(1_200); runCurrent()

        // The OC flash, through the reboot it causes.
        r.ota.start(espImage("oc-v2"))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        assertIs<OtaSession.State.Rebooting>(r.ota.state.value)
        r.swapSession(null)
        advanceTimeBy(300); runCurrent()
        val fresh = FakeFirmware(backgroundScope).apply {
            configIdentityJson =
                """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"oc-v2"}"""
            fcIdentityJson = """{"type":"fc_identity","fc_fw":"fc-v1"}"""
        }
        val rebuilt = DeviceSession(
            scope = backgroundScope, transport = fresh,
            connectedDeviceName = "TR-R-Rocket", clock = { currentTime },
        )
        rebuilt.start()
        r.swapSession(rebuilt)
        advanceTimeBy(1_500); runCurrent()
        val oc = r.ota.state.value
        assertIs<OtaSession.State.Verified>(oc)
        assertEquals("oc-v2", oc.newVersion)

        // "Flash another", then the FC image.
        r.ota.reset()
        assertIs<OtaSession.State.Idle>(r.ota.state.value)
        r.ota.start(espImage("fc-v2"), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        val begin = fresh.commandFrames.last { it[0].toInt() == BleCommandId.OTA_BEGIN }
        assertEquals(1, begin[1].toInt(), "target byte 1 = relay to the FC")
        assertEquals("fc-v1", r.ota.preFlashVersion)
        fresh.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        fresh.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        // The OC stays up while the FC reboots behind it, and relays its new version.
        fresh.emitTelemetryJson("""{"type":"fc_identity","fc_fw":"fc-v2"}""")
        advanceTimeBy(1_500); runCurrent()

        val fc = r.ota.state.value
        assertIs<OtaSession.State.Verified>(fc)
        assertEquals("fc-v2", fc.newVersion)
        assertEquals(
            1, r.fw.commandFrames.count { it[0].toInt() == BleCommandId.OTA_BEGIN },
            "The dead transport saw nothing of the FC run",
        )
    }

    // ── Failure branches ─────────────────────────────────────────────────

    @Test
    fun rollback_sameVersionBack_reportsRollbackNotSuccess() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()

        // Comes back on the OLD version — the bootloader rolled us back.
        r.swapSession(null)
        advanceTimeBy(300); runCurrent()
        val fresh = FakeFirmware(backgroundScope).apply {
            configIdentityJson =
                """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"v1-old"}"""
        }
        val back = DeviceSession(
            scope = backgroundScope, transport = fresh,
            connectedDeviceName = "TR-R-Rocket", clock = { currentTime },
        )
        back.start()
        r.swapSession(back)
        advanceTimeBy(OtaSession.FW_TIMEOUT_MS + 1_500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.RollbackDetected>(st)
        assertEquals("v1-old", st.version)
    }

    /**
     * #1337.  Bench 2026-09-10: a relay flash landed byte-exact
     * (`state=3 err=0 bytes=647280`), the FC rebooted cleanly, and the app
     * announced "Rollback detected — the new image likely failed to boot".
     * The image was built from the same commit the FC was already running, so
     * the version string did not change and the old check read that as a
     * bootloader revert.  Success is "running the image we sent", not "the
     * string moved".
     */
    @Test
    fun sameVersionImage_landsSuccessfully_verifiesInsteadOfCryingRollback() = runTest {
        val v = "e1a4bee-v9+20260910-1020"
        val r = rig(
            identityJson =
                """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"oc-unchanged"}""",
            fcIdentityJson = """{"type":"fc_identity","fc_fw":"$v"}""",
        )
        advanceTimeBy(1_200); runCurrent()

        // Flash the FC an image carrying exactly the version it already runs.
        r.ota.start(espImage(v), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()

        // An FC relay never drops the BLE link — the peer is the OC.  The FC
        // reboots behind it and reports the same string back.
        advanceTimeBy(OtaSession.FW_TIMEOUT_FC_MS + 1_500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Verified>(
            st,
            "a same-version image that landed is a success, not a rollback",
        )
        assertEquals(v, st.newVersion)
    }

    /**
     * Bench 2026-12-19: a bench image with a built-in replay flight went onto
     * the FC whole and ran, but it never reports its version, so the out
     * computer said "unknown" before and after.  The app called that a
     * rollback: "Still running the previous firmware (unknown)".
     */
    @Test
    fun unknownVersionBeforeAndAfter_isNotReportedNotARollback() = runTest {
        val r = rig(fcIdentityJson = """{"type":"fc_identity","fc_fw":"unknown"}""")
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(espImage("fc-v2"), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        advanceTimeBy(OtaSession.FW_TIMEOUT_FC_MS + 1_500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.VersionNotReported>(st, "not a rollback: $st")
        assertEquals("fc-v2", st.sentVersion)
    }

    /**
     * The out computer now forgets the FC's version at ready_to_boot, so an
     * image that never reports reads "unknown" after a known version before.
     * That is not a new version either.
     */
    @Test
    fun knownVersionThenUnknown_isNotReportedNotVerified() = runTest {
        val r = rig(fcIdentityJson = """{"type":"fc_identity","fc_fw":"fc-v1"}""")
        advanceTimeBy(1_200); runCurrent()
        assertEquals("fc-v1", r.sessionRef()?.identity?.value?.fcFirmwareVersion)
        r.ota.start(espImage("fc-v2"), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitTelemetryJson("""{"type":"fc_identity","fc_fw":"unknown"}""")
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        advanceTimeBy(OtaSession.FW_TIMEOUT_FC_MS + 1_500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.VersionNotReported>(st, "not verified: $st")
        assertEquals("fc-v2", st.sentVersion)
    }

    /** The fix must not cost the good case: "unknown" first, then the sent version. */
    @Test
    fun unknownThenTheSentVersion_verifies() = runTest {
        val r = rig(fcIdentityJson = """{"type":"fc_identity","fc_fw":"unknown"}""")
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(espImage("fc-v2"), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(10_000); runCurrent()
        assertIs<OtaSession.State.Rebooting>(r.ota.state.value, "\"unknown\" must not end the wait")
        r.fw.emitTelemetryJson("""{"type":"fc_identity","fc_fw":"fc-v2"}""")
        advanceTimeBy(500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Verified>(st)
        assertEquals("fc-v2", st.newVersion)
    }

    /**
     * Bench 2026-12-19: a 3,082,656 B FC image's erase and hand-over took
     * 14.2 s, and two tries of it ran out of the flat 20 s.  The window now
     * grows with the image: 32 s for this one.
     */
    @Test
    fun fcBegin_aLargeImageGetsTheLongerWindow() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(3_082_656), targetIsFc = true)
        advanceTimeBy(OtaSession.BEGIN_TIMEOUT_FC_MS + 500); runCurrent()
        assertFalse(
            r.ota.state.value is OtaSession.State.Failed,
            "the 20 s floor must not cut off a 3 MB image's erase",
        )
        advanceTimeBy(32_000L - OtaSession.BEGIN_TIMEOUT_FC_MS); runCurrent()
        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        assertTrue("within 32s" in st.reason, st.reason)
        assertEquals(0, r.fw.otaChunks.size)
    }

    /**
     * The other half of #1337: narrowing the rollback verdict must not delete
     * it.  When the image carried a DIFFERENT version and the device comes
     * back on the old one, the bootloader really did revert.
     */
    @Test
    fun realImage_deviceBackOnOldVersion_stillReportsRollback() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(espImage("v2-new"))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()

        r.swapSession(null)
        advanceTimeBy(300); runCurrent()
        val fresh = FakeFirmware(backgroundScope).apply {
            configIdentityJson =
                """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"v1-old"}"""
        }
        val back = DeviceSession(
            scope = backgroundScope, transport = fresh,
            connectedDeviceName = "TR-R-Rocket", clock = { currentTime },
        )
        back.start()
        r.swapSession(back)
        advanceTimeBy(OtaSession.FW_TIMEOUT_MS + 1_500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.RollbackDetected>(st)
        assertEquals("v1-old", st.version)
    }

    /**
     * #1337 secondary: the Rebooting screen promised a reconnect on an FC
     * flash, where #1094 had already (correctly) stopped waiting for one.
     */
    @Test
    fun rebootingState_saysWhetherAReconnectIsActuallyAwaited() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()

        val fcState = r.ota.state.value
        assertIs<OtaSession.State.Rebooting>(fcState)
        assertFalse(
            fcState.awaitingReconnect,
            "the BLE peer on an FC relay is the OC, which does not reboot",
        )
        assertFalse(r.ota.awaitsRebootReconnect, "so a drop then is an ordinary drop")

        // A local flash does drop the link, so it does wait.
        val r2 = rig()
        advanceTimeBy(1_200); runCurrent()
        r2.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r2.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r2.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()

        val localState = r2.ota.state.value
        assertIs<OtaSession.State.Rebooting>(localState)
        assertTrue(localState.awaitingReconnect)
        assertTrue(r2.ota.awaitsRebootReconnect)
    }

    @Test
    fun verifyFailedDuringPump_abortsAndReportsFirmwareError() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        // 2 ms/write so status notifications interleave with the pump as on
        // a real link; the firmware rejects the 3rd chunk mid-flight.
        r.fw.chunkWriteDelayMs = 2
        r.fw.failOtaAtChunk = 3
        r.ota.start(image(200_000))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        // #2157, GAP-U7: a sentence, with the firmware's word under it.
        assertEquals(
            "The transfer stopped part-way. The out computer keeps the firmware it had. " +
                "Keep the phone next to the rocket and try again.",
            st.reason,
        )
        val detail = st.detail.orEmpty()
        assertTrue(detail.startsWith("Transfer refused: bad_offset, "), "keeps the firmware token: $detail")
        assertTrue(detail.endsWith(" of 200000 B taken"), "and the byte counts: $detail")
        assertTrue(r.fw.commandFrames.any { it[0].toInt() == BleCommandId.OTA_ABORT })
        assertTrue("release" in r.fw.priorityCalls, "priority released on the failure path")
    }

    @Test
    fun beginNotAccepted_timesOutWithoutPumping() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(OtaSession.BEGIN_TIMEOUT_MS + 500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        assertEquals(
            UpdateFailureText.startNotAnswered(UpdateUnit.OUT_COMPUTER, OtaSession.BEGIN_TIMEOUT_MS / 1000).message,
            st.reason,
        )
        assertEquals(0, r.fw.otaChunks.size, "no chunks before the firmware says ready")
        assertTrue(
            r.fw.commandFrames.any { it[0].toInt() == BleCommandId.OTA_ABORT },
            "a begin the device never answered is aborted, so a session it may have opened is closed (#1049)",
        )
    }

    @Test
    fun beginRefused_reportsTheFirmwareTokenNotTheTimeout() = runTest {
        // #1106: the OC refuses to flash its own image while the FC reports
        // INFLIGHT, answering OTA_BEGIN with verify_failed/inflight_refused
        // (bad_payload and bad_target take the same path).  The begin wait
        // fails fast on that status, so the message must carry the token —
        // the timeout wording would hide the one thing the firmware said.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("verify_failed", err = "inflight_refused")
        // 200 ms, not the 5 s window: a refusal is a verdict, not a timeout.
        advanceTimeBy(200); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        // #2157, GAP-U2: in plain words, not the board's own word for it.
        assertEquals(RocketUpdateText.boardRefusal("inflight_refused", isBaseStation = false), st.reason)
        assertEquals(0, r.fw.otaChunks.size, "no chunks after a refused begin")
        assertTrue(
            r.fw.commandFrames.any { it[0].toInt() == BleCommandId.OTA_ABORT },
            "every failure exit after OTA_BEGIN aborts (#1049)",
        )
    }

    // ── #1049: the cached status must not outlive the run ────────────────

    @Test
    fun retryAfterFinishVerifyFailed_beginReadsOnlyAFreshStatus() = runTest {
        // The cached ota_status lived for the whole connection and nothing
        // cleared it.  After a finish-stage verify_failed the next run's
        // begin wait read that stale value on its first poll and failed in
        // 0 ms with "did not accept OTA_BEGIN within 5s" — for a begin the
        // firmware was in fact accepting.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)
        val abortsBefore = r.fw.commandFrames.count { it[0].toInt() == BleCommandId.OTA_ABORT }
        r.fw.emitOtaStatus("verify_failed", err = "sha_mismatch")
        advanceTimeBy(200); runCurrent()
        val failed = r.ota.state.value
        assertIs<OtaSession.State.Failed>(failed)
        // #1094: the byte counts iOS has always printed.
        // #2157, GAP-U7: now under a sentence that says what the unit kept.
        assertEquals(UpdateFailureText.checkFailed(UpdateUnit.OUT_COMPUTER, "sha_mismatch", 0, 600).message, failed.reason)
        assertEquals("Check failed: sha_mismatch, 0 of 600 B taken", failed.detail)
        assertEquals(
            abortsBefore + 1,
            r.fw.commandFrames.count { it[0].toInt() == BleCommandId.OTA_ABORT },
            "a finish-stage failure tells the device the session is over",
        )

        // "Flash another firmware".  The fake never answers the abort, so the
        // stale verify_failed is still the last status this session saw.
        r.ota.reset()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        assertNull(r.sessionRef()?.otaStatus?.value, "cache forgotten at OTA_BEGIN")
        assertIs<OtaSession.State.Loading>(r.ota.state.value, "still waiting, not failed in 0 ms")
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value, "the second run pumped and finished")
    }

    @Test
    fun retryAfterBeginRefusal_beginReadsOnlyAFreshStatus() = runTest {
        // The same trap from the other refusal: a rocket that refused in
        // flight (#1106) and is retried on the same connection after landing
        // must wait for the new verdict, not replay the old one.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("verify_failed", err = "inflight_refused")
        advanceTimeBy(200); runCurrent()
        assertIs<OtaSession.State.Failed>(r.ota.state.value)

        r.ota.reset()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        assertIs<OtaSession.State.Loading>(r.ota.state.value, "still waiting, not failed in 0 ms")
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)
    }

    @Test
    fun finishNeverAcked_failsAfterFinishTimeout() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)
        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS + 500); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        assertEquals(
            UpdateFailureText.checkSilent(UpdateUnit.OUT_COMPUTER, OtaSession.FINISH_TIMEOUT_MS / 1000).message,
            st.reason,
        )
        assertTrue(
            r.fw.commandFrames.any { it[0].toInt() == BleCommandId.OTA_ABORT },
            "a finish the device never answered is aborted (#1049)",
        )
    }

    @Test
    fun aMovingByteCountKeepsTheFinishWaitAlive() = runTest {
        // THE BENCH CASE, out-computer console 2026-09-10 against an
        // 815,696 B image:
        //
        //   [ 5.87] OTA_BEGIN: size=815696
        //   [ 9.10] OTA begin: partition 'ota_1'        <- 3.2 s erase
        //   [43.71] OTA_FINISH (bytes_written=815696)   <- 34.6 s RECEIVING
        //   [44.09] OTA: ready to boot                  <- 0.38 s finish work
        //
        // The app stopped pumping ~26 s before the device saw FINISH — its
        // writes drain out of the phone's BLE stack long after the pump loop
        // returns. So this window is spent watching a transfer still arriving,
        // and the device says so twice a second in `writing` updates whose
        // BYTE COUNT climbs while the state does not change. Keying on the
        // state alone made all of that invisible.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)

        // Four windows' worth of elapsed time, each punctuated by the 2 Hz
        // update a live transfer produces.
        var written = 100_000L
        repeat(4) {
            advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS - 1_000); runCurrent()
            written += 50_000L
            r.fw.emitOtaStatus("writing", bytes = written)
            advanceTimeBy(200); runCurrent()
        }
        assertIs<OtaSession.State.Verifying>(
            r.ota.state.value,
            "bytes were still climbing, so this was never a stall",
        )

        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        assertTrue(r.ota.state.value !is OtaSession.State.Failed)
    }

    @Test
    fun aStuckByteCountStillTimesOut() = runTest {
        // The other half, and the reason this is progress rather than mere
        // chatter: a device repeating the SAME byte count is not making any,
        // and must still fail. Otherwise a wedged transfer waits forever.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()

        repeat(3) {
            r.fw.emitOtaStatus("writing", bytes = 250_000L)   // same number every time
            advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS / 3); runCurrent()
        }
        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
    }

    @Test
    fun verifyingRestartsTheFinishBudget() = runTest {
        // #773: the finish window is a NO-PROGRESS budget, not a total. A
        // device that keeps saying it is working must never be cut off — the
        // app cannot see inside esp_ota_end(), so "has it said anything
        // lately" is the only honest question it can ask.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)

        // Sit almost the whole budget, then prove we are alive.
        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS - 1_000); runCurrent()
        r.fw.emitOtaStatus("verifying")
        advanceTimeBy(200); runCurrent()

        // Past the point the old fixed window would have given up.
        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS - 1_000); runCurrent()
        assertIs<OtaSession.State.Verifying>(
            r.ota.state.value,
            "the heartbeat restarted the budget, so this is not a timeout",
        )

        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        assertTrue(
            r.ota.state.value !is OtaSession.State.Failed,
            "finish completed: ${r.ota.state.value}",
        )
    }

    @Test
    fun olderFirmwareThatSaysNothingStillTimesOutTheSameWay() = runTest {
        // Firmware from before the heartbeat goes ready -> silence -> terminal.
        // Nothing restarts the budget, so the wait must behave exactly as the
        // old fixed one did — this is the compatibility the change rests on.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)

        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS - 2_000); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value, "not yet")

        advanceTimeBy(3_000); runCurrent()
        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        assertTrue("did not confirm the file" in st.reason, "says the device never reported: ${st.reason}")
    }

    @Test
    fun aDeviceThatGoesQuietAfterVerifyingSaysWhichFailureItWas() = runTest {
        // The two silences mean different things to an operator: nothing at
        // all may be a lost FINISH, whereas stopping mid-verify means the
        // image may already be committed — do not power-cycle yet.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("verifying")
        advanceTimeBy(200); runCurrent()

        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS + 500); runCurrent()
        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        assertEquals(
            UpdateFailureText.checkStalled(UpdateUnit.OUT_COMPUTER, OtaSession.FINISH_TIMEOUT_MS / 1000).message,
            st.reason,
            "names what the device last said",
        )
    }

    @Test
    fun fcFinishWindowOutlastsTheLocalOne() = runTest {
        // Bench 2026-07-28: a real 591.7 kB FC flash was still running when the
        // 15 s local window expired — the FC finished, rebooted and ran the new
        // image, but the app had already called it a failure.  Finish gets the
        // same FC-path stretch that begin and fw-publish already had.
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)

        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS + 500); runCurrent()
        assertIs<OtaSession.State.Verifying>(
            r.ota.state.value,
            "the local finish window must not cut off a relayed flash",
        )

        advanceTimeBy(OtaSession.FINISH_TIMEOUT_FC_MS); runCurrent()
        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        assertTrue("60 s" in st.reason, "reports the FC window it actually waited: ${st.reason}")
        assertTrue(st.reason.startsWith("The flight computer "), "and names the computer: ${st.reason}")
    }

    @Test
    fun neverReconnects_failsWithPowerCycleHint() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        r.swapSession(null)             // gone, and never comes back
        advanceTimeBy(OtaSession.RECONNECT_TIMEOUT_MS + 6_000); runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        // #2157, GAP-U7: the unit took the update; what is left is to find it.
        assertEquals(
            UpdateFailureText.notBack(UpdateUnit.OUT_COMPUTER, OtaSession.RECONNECT_TIMEOUT_MS / 1000).message,
            st.reason,
        )
    }

    @Test
    fun tooSmallImage_rejectedBeforeAnyWrite() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        val before = r.fw.commandFrames.size
        r.ota.start(image(32))
        runCurrent()

        val st = r.ota.state.value
        assertIs<OtaSession.State.Failed>(st)
        assertTrue("too small" in st.reason)
        assertEquals("32 bytes", st.detail)
        assertEquals(before, r.fw.commandFrames.size, "nothing sent for a bogus file")
    }

    @Test
    fun cancel_sendsAbort() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(200_000))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        runCurrent()
        r.ota.cancel()
        runCurrent()

        assertIs<OtaSession.State.Failed>(r.ota.state.value)
        assertTrue(r.fw.commandFrames.any { it[0].toInt() == BleCommandId.OTA_ABORT })
    }

    // ── Cancel stays "Update cancelled" in every phase ───────────────────
    // job.cancel() throws a CancellationException out of every delay(), which
    // unwinds runFlow before it can write state; these pin that, because the
    // iOS twin had to add explicit early returns to get the same (its waits
    // caught the cancellation as a timeout, and a cancel during the reboot
    // phase fell through to a spurious rollback verdict).

    private fun abortCount(r: Rig) = r.fw.commandFrames.count { it[0].toInt() == BleCommandId.OTA_ABORT }

    private val cancelled =
        UpdateFailureText.cancelled(UpdateUnit.OUT_COMPUTER, whileChecking = false).let {
            OtaSession.State.Failed(it.message, it.detail)
        }

    /** The unit may have finished first: only its version settles which firmware it runs. */
    private val cancelledWhileChecking =
        UpdateFailureText.cancelled(UpdateUnit.OUT_COMPUTER, whileChecking = true).let {
            OtaSession.State.Failed(it.message, it.detail)
        }

    @Test
    fun cancelDuringBeginWait_staysCancelled() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.ota.cancel()
        runCurrent()
        assertEquals(cancelled, r.ota.state.value)

        advanceTimeBy(OtaSession.BEGIN_TIMEOUT_MS + 500); runCurrent()
        assertEquals(cancelled, r.ota.state.value, "the begin timeout must not overwrite the cancel")
        assertEquals(1, abortCount(r), "one abort, from cancel()")
        assertEquals(0, r.fw.otaChunks.size)
    }

    @Test
    fun cancelDuringFinishWait_staysCancelled() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        assertIs<OtaSession.State.Verifying>(r.ota.state.value)
        r.ota.cancel()
        runCurrent()
        assertEquals(cancelledWhileChecking, r.ota.state.value)

        advanceTimeBy(OtaSession.FINISH_TIMEOUT_MS + 500); runCurrent()
        assertEquals(cancelledWhileChecking, r.ota.state.value, "the finish timeout must not overwrite the cancel")
        assertEquals(1, abortCount(r), "one abort, from cancel()")
    }

    @Test
    fun cancelWhileRebooting_staysCancelled() = runTest {
        val r = rig()
        advanceTimeBy(1_200); runCurrent()
        r.ota.start(image(600))
        advanceTimeBy(100); runCurrent()
        r.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        r.fw.emitOtaStatus("ready_to_boot")
        advanceTimeBy(200); runCurrent()
        assertIs<OtaSession.State.Rebooting>(r.ota.state.value)
        r.ota.cancel()
        runCurrent()
        assertFalse(r.ota.awaitsRebootReconnect, "a cancel ends the fleet's reboot reconnect")

        // Link still up, firmware unchanged: the path that read as a rollback.
        advanceTimeBy(OtaSession.RECONNECT_TIMEOUT_MS + OtaSession.FW_TIMEOUT_MS + 6_000); runCurrent()
        assertEquals(cancelledWhileChecking, r.ota.state.value, "neither the reconnect timeout nor a rollback verdict may overwrite the cancel")
        assertEquals(1, abortCount(r))
    }

    // ── FC-target specifics (#8 P4) ──────────────────────────────────────

    @Test
    fun fcTarget_setsTargetByteAndComparesTheFcVersion() = runTest {
        // OC reports its own fw AND the FC's; an FC OTA must watch the latter.
        val r = rig(
            identityJson =
                """{"type":"config_identity","uid":"oc1","un":"Rocket","nid":5,"rid":1,"dt":"R","fw":"oc-1"}""",
        )
        advanceTimeBy(1_200); runCurrent()
        r.fw.emitTelemetryJson("""{"type":"fc_identity","fc_fw":"fc-old"}""")
        advanceTimeBy(100); runCurrent()
        assertEquals("fc-old", r.sessionRef()?.identity?.value?.fcFirmwareVersion)

        r.ota.start(image(600), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        val begin = r.fw.commandFrames.last { it[0].toInt() == BleCommandId.OTA_BEGIN }
        assertEquals(1, begin[1].toInt(), "target byte 1 = relay to the FC")
        assertEquals("fc-old", r.ota.preFlashVersion, "pre-flash version read from the FC, not the OC")

        // The FC begin window is the long one — still waiting at the local timeout.
        advanceTimeBy(OtaSession.BEGIN_TIMEOUT_MS + 500); runCurrent()
        assertIs<OtaSession.State.Loading>(r.ota.state.value.let { if (it is OtaSession.State.Loading) it else it })
    }

    // ── #627 relay pacing ────────────────────────────────────────────────

    @Test
    fun fcRelayPumpIsPacedButTheLocalPumpIsNot() = runTest {
        // 60 kB at the 12 kB/s relay cap = ~5 s of pacing. The local path has
        // no relay to overrun, so it must stay uncapped — a cap there would
        // turn the bench-proven ~68 kB/s OC flash into a 60-second crawl.
        val bytes = 60_000

        val local = rig()
        advanceTimeBy(1_200); runCurrent()
        val localStart = currentTime
        local.ota.start(image(bytes), targetIsFc = false)
        advanceTimeBy(100); runCurrent()
        local.fw.emitOtaStatus("ready")
        advanceTimeBy(500); runCurrent()
        val localElapsed = currentTime - localStart
        assertIs<OtaSession.State.Verifying>(
            local.ota.state.value,
            "local pump should have run straight through",
        )
        assertTrue(
            localElapsed < 2_000,
            "local pump must not be throttled (took ${localElapsed}ms)",
        )

        val relay = rig()
        advanceTimeBy(1_200); runCurrent()
        val relayStart = currentTime
        relay.ota.start(image(bytes), targetIsFc = true)
        advanceTimeBy(100); runCurrent()
        relay.fw.emitOtaStatus("ready")
        // Well past the local pump's duration, the relay pump is still going.
        advanceTimeBy(2_000); runCurrent()
        assertIs<OtaSession.State.Uploading>(
            relay.ota.state.value,
            "relay pump should still be throttled here, not finished",
        )

        advanceTimeBy(10_000); runCurrent()
        assertIs<OtaSession.State.Verifying>(relay.ota.state.value)
        val relayElapsed = currentTime - relayStart
        val impliedRate = bytes * 1000L / relayElapsed
        assertTrue(
            impliedRate <= OtaTimeouts.FC_RELAY_MAX_BYTES_PER_SEC,
            "relay pump ran at ${impliedRate} B/s, over the " +
                "${OtaTimeouts.FC_RELAY_MAX_BYTES_PER_SEC} B/s cap that keeps " +
                "the OC's mbuf pool alive (#627)",
        )
    }

    // ── Chunk sizing ─────────────────────────────────────────────────────

    @Test
    fun chunkSize_isMtuMinusAttAndHeader_withFloor() {
        assertEquals(507, Commands.otaMaxChunkSize(517))
        assertEquals(502, Commands.otaMaxChunkSize(512))
        assertEquals(20, Commands.otaMaxChunkSize(23), "BLE default MTU floors at 20 B")
        assertEquals(20, Commands.otaMaxChunkSize(0), "never returns a non-positive chunk")
    }
}
