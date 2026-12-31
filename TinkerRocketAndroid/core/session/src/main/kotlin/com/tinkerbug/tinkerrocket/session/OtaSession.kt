package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.EspImage
import com.tinkerbug.tinkerrocket.protocol.OtaStatusUpdate
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.security.MessageDigest
import java.util.Locale

/**
 * Drives an OTA upload end-to-end — port of iOS OTASession.swift:
 * hash image → OTA_BEGIN → chunk pump → OTA_FINISH → await reboot →
 * await reconnect → compare the new firmware version against the
 * pre-flash one.
 *
 * **Lifetime**: keyed by device id and owned ABOVE the [DeviceSession], because
 * the session object is destroyed and recreated across the post-OTA
 * disconnect/reconnect (#140).  The flow therefore never captures a session —
 * it re-resolves one through [sessionLookup] on every poll, which is what lets
 * it survive the reboot and still see the new firmware version.
 *
 * All timing is `delay()`-driven off [scope] so virtual time drives the tests.
 */
public class OtaSession(
    private val scope: CoroutineScope,
    /** Resolves the CURRENT session for this device, or null between reconnects. */
    private val sessionLookup: () -> DeviceSession?,
    private val sha256: (ByteArray) -> ByteArray = { MessageDigest.getInstance("SHA-256").digest(it) },
    /**
     * Wall clock for the #627 FC-relay pacing only.  Injectable because the
     * pacer credits real elapsed time against the rate budget, and under
     * `runTest` a real clock would read ~0 while virtual time races ahead —
     * tests supply their own so the pacing is deterministic.
     */
    private val nanoTime: () -> Long = System::nanoTime,
) {

    public sealed interface State {
        public data object Idle : State
        /** Reading the image + computing its SHA-256. */
        public data object Loading : State
        public data class Uploading(val bytesSent: Long, val totalBytes: Long) : State
        /** OTA_FINISH sent, awaiting ready_to_boot. */
        public data object Verifying : State
        /**
         * The device is rebooting.  [awaitingReconnect] is false on an FC
         * relay: the BLE peer is the out computer, which does not reboot, so
         * there is no link drop to wait through (#1094) and saying otherwise
         * misdescribes the wait to the operator (#1337).
         */
        public data class Rebooting(val awaitingReconnect: Boolean) : State
        public data class Verified(val newVersion: String) : State
        /**
         * The device came back on the pre-flash version while the image we
         * sent carried a DIFFERENT one — the bootloader reverted.  A same-
         * version image can never land here; see the terminal decision in
         * [runFlow] (#1337).
         */
        public data class RollbackDetected(val version: String) : State
        /**
         * The device took the whole image and restarted, but reported no
         * version ("unknown" or nothing) within the window, so the app cannot
         * tell which image runs.  Not a rollback: before = after = "unknown"
         * said nothing about the image (2026-12-19, a bench image with a
         * built-in replay flight that never reported its version).
         * [sentVersion] is the image's own, "" when it carries none.
         */
        public data class VersionNotReported(val sentVersion: String) : State
        /**
         * [reason] is the sentence for the person holding the phone, [detail]
         * the unit's own word and the byte counts under it ([UpdateFailure]).
         */
        public data class Failed(val reason: String, val detail: String? = null) : State
    }

    private val _state = MutableStateFlow<State>(State.Idle)
    public val state: StateFlow<State> = _state.asStateFlow()

    public var preFlashVersion: String = ""
        private set
    public var imageSize: Int = 0
        private set
    public var imageSha256Hex: String = ""
        private set

    /**
     * Version string from the picked image's own `esp_app_desc_t`, or "" when
     * the file carries no readable app descriptor.  This is what the flash is
     * verified AGAINST (#1337) — see step 7.
     */
    public var imageVersion: String = ""
        private set

    private var job: Job? = null

    /**
     * The unit the latest run is for. It names the unit in what the run says,
     * also on the page shown while the unit is away restarting.
     */
    public var unit: UpdateUnit = UpdateUnit.OUT_COMPUTER
        private set

    private fun fail(failure: UpdateFailure) {
        _state.value = State.Failed(failure.message, failure.detail)
    }

    public val isRunning: Boolean
        get() = when (_state.value) {
            is State.Loading, is State.Uploading, is State.Verifying, is State.Rebooting -> true
            else -> false
        }

    /** The run is over, well or badly: the screen shows its result until a new file or a retry. */
    public val hasEnded: Boolean
        get() = when (_state.value) {
            is State.Verified, is State.RollbackDetected, is State.VersionNotReported, is State.Failed -> true
            else -> false
        }

    /**
     * True while this flash is waiting for its board to come back from the
     * reboot the flash itself caused: the one link drop the fleet reconnects
     * after on its own (`FleetManager`'s `rebootReconnectExpected`). Every
     * other drop stays disconnected until the user connects again. False on an
     * FC relay (the BLE peer, the out computer, does not reboot) and false
     * again as soon as the run ends, so a reconnect in progress stops at its
     * next attempt.
     */
    public val awaitsRebootReconnect: Boolean
        get() = (_state.value as? State.Rebooting)?.awaitingReconnect == true

    /** Start (or restart) an OTA run for [image]. */
    public fun start(image: ByteArray, targetIsFc: Boolean = false) {
        job?.cancel()
        job = scope.launch { runFlow(image, targetIsFc) }
    }

    /** User cancel: OTA_ABORT + tear down. Always safe on the firmware side. */
    public fun cancel() {
        job?.cancel()
        job = null
        sessionLookup()?.let {
            it.releaseConnectionPriority()
            it.sendBareCommand(BleCommandId.OTA_ABORT)
        }
        // A cancel that lands while the unit checks the file, or after, may
        // have lost the race: the unit's version is then the only witness.
        val checking = _state.value is State.Verifying || _state.value is State.Rebooting
        fail(UpdateFailureText.cancelled(unit, whileChecking = checking))
    }

    /** Back to Idle so the same instance can drive another run. */
    public fun reset() {
        job?.cancel()
        job = null
        preFlashVersion = ""
        imageSize = 0
        imageSha256Hex = ""
        imageVersion = ""
        _state.value = State.Idle
    }

    // ── Flow ─────────────────────────────────────────────────────────────

    private suspend fun runFlow(image: ByteArray, targetIsFc: Boolean) {
        // 1. Hash + sanity-check the image.
        _state.value = State.Loading
        unit = UpdateUnit.of(targetIsFc, sessionLookup()?.isBaseStation == true)
        if (image.size < MIN_IMAGE_BYTES) {
            fail(UpdateFailureText.fileTooSmall(unit, image.size))
            return
        }
        val sha = sha256(image)
        imageSize = image.size
        imageSha256Hex = sha.joinToString("") { String.format(Locale.ROOT, "%02x", it) }
        // What this image says it IS.  Empty for a file with no readable app
        // descriptor, which step 7 falls back to the old heuristic for.
        imageVersion = EspImage.parse(image)?.version.orEmpty()

        // An FC OTA changes the FC's version (relayed as fcFirmwareVersion);
        // the OC's own firmwareVersion is untouched — so the rollback check
        // must read the version belonging to the CHOSEN TARGET, else an FC
        // OTA always looks like "version unchanged" (#8 P4).
        preFlashVersion = versionFor(targetIsFc).orEmpty()

        val begin = sessionLookup()
        if (begin == null || !begin.isConnected.value) {
            fail(UpdateFailureText.notConnected(unit))
            return
        }

        // 2. OTA_BEGIN, then wait for the firmware to accept it.  Forget the
        // cached status first: the wait must only ever read a status the
        // device sent AFTER this begin.  A verify_failed left over from the
        // previous run on this connection otherwise failed it on the first
        // poll, in 0 ms, with a stale token (#1049).
        begin.clearOtaStatus()
        begin.sendCommandFrame(Commands.otaBegin(targetIsFc, image.size.toLong(), sha))
        // The FC's erase grows with the image (OtaTimeouts.beginMillis).
        val beginTimeout = OtaTimeouts.beginMillis(targetIsFc, image.size.toLong())
        if (!awaitOtaState(OtaStatusUpdate.State.READY, beginTimeout)) {
            // A refused begin is answered, not ignored: verify_failed with a
            // token (bad_payload, bad_target, inflight_refused — #1106).  The
            // wait fails fast on it, so the timeout wording would both hide
            // the one thing the firmware said and claim a wait that never
            // happened.  Same shape as the finish handling below.
            val st = sessionLookup()?.otaStatus?.value
            fail(
                if (st?.state == OtaStatusUpdate.State.VERIFY_FAILED) {
                    // In flight and firing get their own sentence (#2157,
                    // GAP-U2); the unit's word goes under every other one.
                    UpdateFailureText.startRefused(unit, st.err)
                } else {
                    UpdateFailureText.startNotAnswered(unit, beginTimeout / 1000)
                },
            )
            // Every failure exit after OTA_BEGIN aborts, so the device and the
            // app agree the session is over (#1049).  A begin the device never
            // answered may still have opened one: locally that keeps the OC's
            // gauge poll gated, and on the relay path the OC raises its
            // session flags before the FC answers, so a silent FC can be left
            // parked in OTA data mode with nothing but this to release it.
            sessionLookup()?.sendBareCommand(BleCommandId.OTA_ABORT)
            return
        }

        // 3. Chunk pump.  Tighter connection interval for the pump ONLY —
        // the firmware owns connection-parameter policy the rest of the
        // time (#519/#524), so this is released on every exit path.
        val pumpSession = sessionLookup()
        pumpSession?.requestConnectionPriorityHigh()
        try {
            val chunkSize = Commands.otaMaxChunkSize(pumpSession?.negotiatedMtu?.value ?: 23)
            var offset = 0
            // #627: the relay path has a drain rate the OC can actually sustain;
            // exceed it and its BLE stack wedges (see FC_RELAY_MAX_BYTES_PER_SEC).
            // A local OC OTA has no relay and stays uncapped.
            val pumpStartNs = if (targetIsFc) nanoTime() else 0L
            _state.value = State.Uploading(0, image.size.toLong())
            while (offset < image.size) {
                if (!scope.isActive) return

                // A rejected chunk shows up as verify_failed mid-pump; bail
                // rather than pushing the remaining megabyte at a dead session.
                val st = sessionLookup()?.otaStatus?.value
                if (st?.state == OtaStatusUpdate.State.VERIFY_FAILED) {
                    fail(UpdateFailureText.transferRefused(unit, st.err, st.bytes, image.size.toLong()))
                    sessionLookup()?.sendBareCommand(BleCommandId.OTA_ABORT)
                    return
                }

                val live = sessionLookup()
                if (live == null || !live.isConnected.value) {
                    fail(UpdateFailureText.linkLost(unit, offset.toLong(), image.size.toLong()))
                    return
                }

                val end = minOf(offset + chunkSize, image.size)
                val chunk = image.copyOfRange(offset, end)
                val isLast = end == image.size
                // #1094: a user cancel resumes the cancelled write as a
                // CancellationException, and `runCatching` catches Throwable —
                // so cancel()'s own "Cancelled" state was overwritten with
                // "Chunk write failed at offset N" and a SECOND OTA_ABORT was
                // sent. Which message the operator ended up reading was a
                // cross-thread race. Let cancellation through untouched.
                val ok = try {
                    live.writeOtaChunk(Commands.otaChunkFrame(offset.toLong(), chunk, isLast))
                    true
                } catch (e: kotlin.coroutines.cancellation.CancellationException) {
                    throw e
                } catch (_: Exception) {
                    false
                }
                if (!ok) {
                    fail(UpdateFailureText.writeFailed(unit, offset.toLong(), image.size.toLong()))
                    sessionLookup()?.sendBareCommand(BleCommandId.OTA_ABORT)
                    return
                }
                offset = end
                _state.value = State.Uploading(offset.toLong(), image.size.toLong())

                if (targetIsFc && offset < image.size) {
                    val elapsedMs = (nanoTime() - pumpStartNs) / 1_000_000L
                    val pause = OtaTimeouts.fcRelayPaceDelayMs(offset.toLong(), elapsedMs)
                    if (pause > 0) delay(pause)
                }
            }
        } finally {
            sessionLookup()?.releaseConnectionPriority()
        }

        // 4. OTA_FINISH → the firmware verifies the SHA over what it stored.
        _state.value = State.Verifying
        sessionLookup()?.sendBareCommand(BleCommandId.OTA_FINISH)
        val finishTimeout = if (targetIsFc) FINISH_TIMEOUT_FC_MS else FINISH_TIMEOUT_MS
        val outcome = awaitFinish(finishTimeout)
        if (outcome != FinishOutcome.READY) {
            val st = sessionLookup()?.otaStatus?.value
            fail(
                if (st?.state == OtaStatusUpdate.State.VERIFY_FAILED) {
                    // #1094: the byte count separates the two faults the word
                    // alone does not: short of the image size means the relay
                    // dropped chunks, the full size with a SHA failure means
                    // they arrived corrupted (iOS prints the same pair).
                    // A launch during the transfer is refused here, and the
                    // board discards what it took: that gets its sentence too
                    // (#2157).
                    UpdateFailureText.checkFailed(unit, st.err, st.bytes, image.size.toLong())
                } else if (outcome == FinishOutcome.TIMED_OUT_VERIFYING) {
                    // The device said it was working and then stopped saying
                    // anything. Distinct from silence, and the operator should
                    // be told which: this one means leave it on.
                    UpdateFailureText.checkStalled(unit, finishTimeout / 1000)
                } else {
                    UpdateFailureText.checkSilent(unit, finishTimeout / 1000)
                },
            )
            // Same rule as the begin failures: the session is over on both
            // sides (#1049).  Harmless after a verify_failed the firmware has
            // already aborted; decisive after a finish it never answered.
            sessionLookup()?.sendBareCommand(BleCommandId.OTA_ABORT)
            return
        }

        // 5. Device reboots ~500 ms after ready_to_boot.  A destroyed session
        // (lookup returns null) counts as disconnected.
        //
        // #1094: only the BLE peer's OWN firmware makes the link drop. On an
        // FC relay the peer is the out computer, which does not reboot — the
        // FC does, behind it — so there is no disconnect to wait for and this
        // burned the full timeout on every FC flash, with the screen reading
        // "Rebooting" while the FC was in fact rebooting normally. iOS has
        // gated both post-finish waits on the target since its own fix.
        _state.value = State.Rebooting(awaitingReconnect = !targetIsFc)
        if (!targetIsFc) {
            awaitPredicate(DISCONNECT_TIMEOUT_MS) {
                val s = sessionLookup()
                s == null || !s.isConnected.value
            }
        }

        // 6. Reconnect — the fleet builds a NEW session for the same device,
        // which sessionLookup() starts returning. The fleet only reconnects
        // this drop because awaitsRebootReconnect is true here; any other drop
        // stays down until the user connects.
        if (!awaitPredicate(RECONNECT_TIMEOUT_MS) { sessionLookup()?.isConnected?.value == true }) {
            fail(UpdateFailureText.notBack(unit, RECONNECT_TIMEOUT_MS / 1000))
            return
        }

        // 7. Wait for the device to publish the version it is now running.
        //
        // #1337: success is "the device is running the image we SENT", not
        // "the version string changed".  Flashing an image built from the same
        // commit as the running one is an ordinary thing to do — a retry after
        // a failed transfer, a rebuild with no intervening commit, pushing a
        // release onto a board already on it — and it leaves post == pre on a
        // COMPLETELY successful flash.  Comparing against `pre` alone read that
        // as a bootloader revert and told the operator their board would not
        // boot the image, which invites a power-cycle and a re-flash of a board
        // that is fine.  Comparing against the image's own version instead
        // makes the same-build case decidable, and narrows the rollback verdict
        // to the one case where it is sound.
        val fwTimeout = if (targetIsFc) FW_TIMEOUT_FC_MS else FW_TIMEOUT_MS
        val pre = preFlashVersion
        val want = imageVersion
        //
        // "unknown" is what the out computer sends when it holds no FC version
        // (RocketUpdatePlan.isKnown): it is the absence of an answer, never a
        // version to compare.  Read as one, "unknown" before and after looked
        // like an unchanged version and so like a rollback.
        awaitPredicate(fwTimeout) {
            val fw = versionFor(targetIsFc).orEmpty()
            RocketUpdatePlan.isKnown(fw) && (fw == want || fw != pre)
        }
        val post = versionFor(targetIsFc).orEmpty()
        _state.value = when {
            // The image went in whole (ready_to_boot) and the device restarted;
            // it just has not said what it runs.
            !RocketUpdatePlan.isKnown(post) -> State.VersionNotReported(want)
            // Running what we sent.  Conclusive whether or not it differs from
            // what was there before.
            want.isNotEmpty() && post == want -> State.Verified(post)
            // Back on the pre-flash version while the image carried a different
            // one: the bootloader really did revert.
            want.isNotEmpty() && post == pre -> State.RollbackDetected(pre)
            // No readable app descriptor, so `want` tells us nothing — fall
            // back to the string-change heuristic this check used before #1337.
            want.isEmpty() && post == pre -> State.RollbackDetected(pre)
            // Something neither sent nor previously running.  Odd, but it is
            // new, and that is what the old check called success.  (A known
            // version that is not the old one always ends the wait above, so
            // nothing else is left for this branch: the iOS twin has the same
            // four outcomes.)
            else -> State.Verified(post)
        }
    }

    private fun versionFor(targetIsFc: Boolean): String? = sessionLookup()?.identity?.value?.let {
        if (targetIsFc) it.fcFirmwareVersion else it.firmwareVersion
    }

    /** Poll until the firmware reports [expected]; verify_failed fails fast. */
    /** What the finish wait ended on. */
    internal enum class FinishOutcome { READY, VERIFY_FAILED, TIMED_OUT_VERIFYING, TIMED_OUT_SILENT }

    /**
     * Wait for the device to finish, giving it more time whenever it proves it
     * is still working.
     *
     * [timeoutMs] is a NO-PROGRESS budget, not a total: every time the device
     * reports a state it has not just reported, the budget starts again. A
     * device that is demonstrably alive is therefore never cut off by a clock,
     * which is the whole point — the app cannot see inside `esp_ota_end()`, so
     * the only honest question it can ask is "has this device said anything
     * lately", not "has it taken too long".
     *
     * Works unchanged against firmware that never sends `verifying`: nothing
     * resets the budget, so it behaves exactly as the old fixed wait did. It
     * also generalises for free — if the firmware later reports progress
     * repeatedly during the verify, each report extends the wait with no
     * change here.
     */
    private suspend fun awaitFinish(timeoutMs: Long): FinishOutcome {
        // Progress is the STATE AND THE BYTE COUNT, not the state alone.
        //
        // Bench 2026-09-10, out-computer console against an 815,696 B image:
        //
        //   [ 5.87] OTA_BEGIN: size=815696
        //   [ 9.10] OTA begin: partition 'ota_1'        <- 3.2 s erase
        //   [43.71] OTA_FINISH (bytes_written=815696)   <- 34.6 s RECEIVING
        //   [44.09] OTA: ready to boot                  <- 0.38 s finish work
        //
        // The app had stopped pumping ~26 s before the device saw FINISH: its
        // writes sit in the phone's BLE stack and drain long after the pump
        // loop returns. So the finish window is spent watching a transfer that
        // is still arriving, not a device that is verifying — the verify is
        // 380 ms. Keying only on the state made every one of those 2 Hz
        // `writing` updates invisible, because writing -> writing is not a
        // change, and the budget ran down against a device that was visibly
        // working.
        var waited = 0L
        var last = sessionLookup()?.otaStatus?.value?.let { it.state to it.bytes }
        var sawVerifying = last?.first == OtaStatusUpdate.State.VERIFYING
        while (waited < timeoutMs) {
            if (!scope.isActive) return FinishOutcome.TIMED_OUT_SILENT
            val st = sessionLookup()?.otaStatus?.value
            when (st?.state) {
                OtaStatusUpdate.State.READY_TO_BOOT -> return FinishOutcome.READY
                OtaStatusUpdate.State.VERIFY_FAILED -> return FinishOutcome.VERIFY_FAILED
                else -> {}
            }
            val seen = st?.let { it.state to it.bytes }
            if (seen != last) {
                last = seen
                if (st?.state == OtaStatusUpdate.State.VERIFYING) sawVerifying = true
                waited = 0L      // it is alive; start the budget again
                continue
            }
            delay(POLL_MS)
            waited += POLL_MS
        }
        return if (sawVerifying) FinishOutcome.TIMED_OUT_VERIFYING
        else FinishOutcome.TIMED_OUT_SILENT
    }

    private suspend fun awaitOtaState(expected: OtaStatusUpdate.State, timeoutMs: Long): Boolean {
        var waited = 0L
        while (waited < timeoutMs) {
            if (!scope.isActive) return false
            val st = sessionLookup()?.otaStatus?.value
            if (st?.state == expected) return true
            if (st?.state == OtaStatusUpdate.State.VERIFY_FAILED && expected != OtaStatusUpdate.State.VERIFY_FAILED) {
                return false
            }
            delay(POLL_MS)
            waited += POLL_MS
        }
        return false
    }

    private suspend fun awaitPredicate(timeoutMs: Long, predicate: () -> Boolean): Boolean {
        var waited = 0L
        while (waited < timeoutMs) {
            if (!scope.isActive) return false
            if (predicate()) return true
            delay(POLL_MS)
            waited += POLL_MS
        }
        return predicate()
    }

    /**
     * Named views onto [OtaTimeouts], which is the single source of truth and
     * the thing the shared fixture checks.  These read better at the call
     * sites than `millis(OtaStage.X, targetIsFc)` and keep the stage/path
     * pairing in one place instead of at every await.
     */
    public companion object {
        /** ESP32 app images carry a non-trivial header; anything smaller is not firmware. */
        public const val MIN_IMAGE_BYTES: Int = 64

        public const val POLL_MS: Long = OtaTimeouts.POLL_MS

        public val BEGIN_TIMEOUT_MS: Long = OtaTimeouts.millis(OtaStage.BEGIN, false)
        public val BEGIN_TIMEOUT_FC_MS: Long = OtaTimeouts.millis(OtaStage.BEGIN, true)
        public val FINISH_TIMEOUT_MS: Long = OtaTimeouts.millis(OtaStage.FINISH, false)
        public val FINISH_TIMEOUT_FC_MS: Long = OtaTimeouts.millis(OtaStage.FINISH, true)
        public val DISCONNECT_TIMEOUT_MS: Long = OtaTimeouts.millis(OtaStage.DISCONNECT, false)
        public val RECONNECT_TIMEOUT_MS: Long = OtaTimeouts.millis(OtaStage.RECONNECT, false)
        public val FW_TIMEOUT_MS: Long = OtaTimeouts.millis(OtaStage.FW_PUBLISH, false)
        public val FW_TIMEOUT_FC_MS: Long = OtaTimeouts.millis(OtaStage.FW_PUBLISH, true)
    }
}
