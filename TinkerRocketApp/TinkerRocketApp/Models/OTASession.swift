import Foundation
import Combine
import CoreBluetooth
import CryptoKit

/// Drives an OTA upload on a single BLEDevice end-to-end:
/// load file → SHA-256 → OTA_BEGIN → chunk pump → OTA_FINISH →
/// wait for reboot → wait for reconnect → compare new fw vs pre-flash fw.
///
/// Lifetime: owned by BLEFleet per peripheral (`BLEFleet.otaSession(for:)`) —
/// survives view churn across the post-OTA disconnect/reconnect so
/// FirmwareUpdateView can pick up the final state when the user navigates
/// back. A device with no peripheral keeps its own. Call reset() to clear
/// for the next run.
///
/// Per design doc §5 (docs/plans/08-ota-firmware-update.md).
@MainActor
final class OTASession: ObservableObject {

    enum State: Equatable {
        case idle
        case loading                                              // reading file + computing SHA
        case uploading(bytesSent: Int, totalBytes: Int)
        case verifying                                            // OTA_FINISH sent, awaiting ready_to_boot
        case rebooting                                            // disconnected, waiting up to 60 s for reconnect
        case verified(newVersion: String)                         // new fw confirmed on reconnect
        case rollbackDetected(version: String)                    // post-reboot fw same as pre-flash fw
        /// The device took the whole image and restarted, but reported no
        /// version ("unknown" or nothing) within the window, so the app cannot
        /// tell which image runs. Not a rollback: before = after = "unknown"
        /// said nothing about the image (2026-12-19, a bench image with a
        /// built-in replay flight that never reported its version).
        /// `sentVersion` is the image's own, "" when it carries none.
        case versionNotReported(sentVersion: String)
        /// `reason` is the sentence for the person holding the phone, `detail`
        /// the unit's own word and the byte counts under it (`UpdateFailure`).
        case failed(reason: String, detail: String? = nil)
    }

    @Published private(set) var state: State = .idle

    let peripheralID: UUID

    // Link lookup, re-resolved on every access — the device object behind it
    // is destroyed+recreated on every BLE disconnect/reconnect (#140) while
    // the session lives on, so it must never be captured.  Same design as
    // Android's `sessionLookup`; the fleet-owning init below builds the
    // closure with a weak fleet (BLEFleet owns this OTASession via
    // `otaSessions[peripheralID]`, so a strong cycle would leak both).
    private let linkLookup: () -> (any OTALink)?

    /// The current link for our peripheral, or nil between reconnects.
    var device: (any OTALink)? { linkLookup() }

    /// Test hook: scales every wait (timeouts + poll interval) so the flow
    /// tests run the REAL windows at 1/200th speed instead of wall-clock.
    /// Reported timeout seconds in failure text stay unscaled — the messages
    /// are part of the contract (the FC-window test asserts on "60s").
    var timeScale: Double = 1.0

    private(set) var preFlashFirmwareVersion: String = ""
    private(set) var imageSize: Int = 0
    private(set) var imageSha256Hex: String = ""
    /// Version from the picked image's own `esp_app_desc_t`, or "" when the
    /// file carries no readable descriptor. What the flash is verified
    /// AGAINST (#1337) — see the terminal decision in `runFlow`.
    private(set) var imageVersion: String = ""
    /// Whether the run in flight targets the FLIGHT computer. #1337: only a
    /// flash of the BLE peer's OWN firmware drops the link, so the reboot
    /// wait means different things on the two paths and the UI must say so.
    private(set) var targetIsFC: Bool = false
    /// The unit the latest run is for. It names the unit in what the run says.
    private(set) var unit: UpdateUnit = .outComputer

    private func fail(_ failure: UpdateFailure) {
        state = .failed(reason: failure.message, detail: failure.detail)
    }

    /// True while this flash is waiting for its board to come back from the
    /// reboot the flash itself caused: the one link drop the fleet reconnects
    /// after on its own (`BLEFleet.rebootReconnectExpected`). Every other drop
    /// stays disconnected until the user connects again. False on an FC relay:
    /// the BLE peer is the out computer, which does not reboot. False again as
    /// soon as the run ends (verified, rollback, failed, cancelled), so a
    /// reconnect in progress stops at its next attempt.
    var awaitsRebootReconnect: Bool { state == .rebooting && !targetIsFC }

    private var task: Task<Void, Never>?

    init(fleet: BLEFleet, peripheralID: UUID) {
        self.peripheralID = peripheralID
        self.linkLookup = { [weak fleet] in
            fleet?.devices.first { $0.peripheralID == peripheralID }
        }
    }

    /// Seam init for tests (and any future non-fleet owner).
    init(peripheralID: UUID = UUID(), linkLookup: @escaping () -> (any OTALink)?) {
        self.peripheralID = peripheralID
        self.linkLookup = linkLookup
    }

    deinit {
        task?.cancel()
    }

    /// Kick off the OTA flow. Reads `fileURL` (typically from `.fileImporter`)
    /// into memory, computes its SHA-256, then walks the state machine.
    /// Re-callable: cancels any prior in-flight run.
    func start(fileURL: URL, targetIsFC: Bool = false) {
        task?.cancel()
        task = Task { [weak self] in
            await self?.runFlow(fileURL: fileURL, targetIsFC: targetIsFC)
        }
    }

    /// Data-direct entry (the flow tests use this; file loading is the only
    /// step they skip — everything downstream is the production path).
    func start(data: Data, targetIsFC: Bool = false) {
        task?.cancel()
        task = Task { [weak self] in
            await self?.runFlow(fileData: data, targetIsFC: targetIsFC)
        }
    }

    /// User-initiated cancel. Sends OTA_ABORT and tears the task down.
    ///
    /// "Cancelled" is the state that stays on screen: every wait in the flow
    /// returns early once the task is cancelled, without writing state or
    /// aborting again — the Kotlin twin unwinds on CancellationException and
    /// gets the same for free. Before that, the sleep's cancellation error
    /// landed in the begin/finish catch blocks and overwrote "Cancelled" with
    /// the timeout wording, and a cancel during the reboot phase fell through
    /// the reconnect and version waits to a spurious rollback verdict.
    func cancel() {
        task?.cancel()
        device?.sendOtaAbort()
        // A cancel that lands while the unit checks the file, or after, may
        // have lost the race: the unit's version is then the only witness.
        let checking = state == .verifying || state == .rebooting
        fail(UpdateFailureText.cancelled(unit, whileChecking: checking))
    }

    /// Reset back to .idle so the same instance can drive another OTA run.
    /// Called by the UI's "Flash another firmware" button after .verified /
    /// .rollbackDetected / .failed.
    func reset() {
        task?.cancel()
        preFlashFirmwareVersion = ""
        imageSize = 0
        imageSha256Hex = ""
        state = .idle
    }

    // MARK: - Flow

    private func runFlow(fileURL: URL, targetIsFC: Bool) async {
        state = .loading
        unit = UpdateUnit.of(targetIsFC: targetIsFC, isBaseStation: device?.isBaseStation == true)
        let didOpen = fileURL.startAccessingSecurityScopedResource()
        defer { if didOpen { fileURL.stopAccessingSecurityScopedResource() } }

        let fileData: Data
        do {
            fileData = try Data(contentsOf: fileURL)
        } catch {
            fail(UpdateFailureText.fileUnreadable(unit, error: error.localizedDescription))
            return
        }
        await runFlow(fileData: fileData, targetIsFC: targetIsFC)
    }

    private func runFlow(fileData: Data, targetIsFC: Bool) async {
        // ---- 1. Size gate + SHA-256 ----
        state = .loading
        unit = UpdateUnit.of(targetIsFC: targetIsFC, isBaseStation: device?.isBaseStation == true)
        if fileData.count < 64 {   // ESP32 app images have a non-trivial header
            fail(UpdateFailureText.fileTooSmall(unit, bytes: fileData.count))
            return
        }

        let sha = Data(SHA256.hash(data: fileData))
        self.targetIsFC = targetIsFC
        imageSize = fileData.count
        imageSha256Hex = sha.map { String(format: "%02x", $0) }.joined()
        // What this image says it IS. Empty for a file with no readable app
        // descriptor, which the terminal decision falls back for.
        imageVersion = EspImage.parse(fileData)?.version ?? ""
        // An FC OTA changes the *FC's* version (relayed as fcFirmwareVersion);
        // the OC's own firmwareVersion is untouched by an FC-only update — so the
        // rollback check must compare the right device's version for the chosen
        // target, else an FC OTA always looks like "version unchanged" (#8 P4).
        preFlashFirmwareVersion = (targetIsFC ? device?.fcFirmwareVersion
                                              : device?.firmwareVersion) ?? ""

        // ---- 2. Send OTA_BEGIN ----
        guard let beginDevice = device, beginDevice.isConnected else {
            fail(UpdateFailureText.notConnected(unit))
            return
        }
        // Forget the cached status first: the wait below must only ever read
        // a status the device sent AFTER this begin. A verify_failed left over
        // from the previous run on this connection otherwise failed it on the
        // first poll, in 0 ms, with a stale token (#1049).
        beginDevice.clearOtaStatus()
        beginDevice.sendOtaBegin(targetIsFC: targetIsFC, totalSize: UInt32(fileData.count), sha256: sha)

        // ---- 3. Wait for status=ready ----
        // The FC relay round-trip (BLE -> OC -> I2C poll -> FC erases ota_1 ->
        // I2S -> OC -> BLE) is far slower than a local OTA's begin, so give it
        // a much longer window before declaring failure (#8 Phase 4), and the
        // FC's erase grows with the image (OTATimeouts.beginSeconds).
        let beginTimeoutS = OTATimeouts.beginSeconds(targetIsFC: targetIsFC,
                                                     imageBytes: fileData.count)
        do {
            try await awaitOtaState(.ready, timeout: beginTimeoutS)
        } catch is CancellationError {
            // cancel() has already reported "Cancelled" and sent OTA_ABORT (or
            // a start() re-call has already replaced this task): a cancelled
            // run must not touch state again. See cancel().
            return
        } catch {
            if let st = device?.otaStatus, st.state == .verifyFailed {
                // A refused begin is answered, not ignored: verify_failed with
                // a token (bad_payload, bad_target, inflight_refused — #1106).
                // The wait fails fast on it, so the timeout wording would both
                // hide the one thing the firmware said and claim a wait that
                // never happened. Same shape as the finish handling below.
                // In flight and firing get their own sentence (#2157,
                // GAP-U2); the unit's word goes under every other one.
                fail(UpdateFailureText.startRefused(unit, err: st.err))
            } else {
                fail(UpdateFailureText.startNotAnswered(unit, timeoutS: Int(beginTimeoutS)))
            }
            // Every failure exit after OTA_BEGIN aborts, so the device and the
            // app agree the session is over (#1049). A begin the device never
            // answered may still have opened one: locally that keeps the OC's
            // gauge poll gated, and on the relay path the OC raises its
            // session flags before the FC answers, so a silent FC can be left
            // parked in OTA data mode with nothing but this to release it.
            device?.sendOtaAbort()
            return
        }

        // ---- 4. Chunk pump (writeWithoutResponse, serial) ----
        // Pipelining at the GATT API level didn't help (#16 first attempt) —
        // CoreBluetooth still serializes write-with-response at the link
        // layer, ~2.5 KB/s. Switching the underlying writeValue type to
        // .withoutResponse lets iOS batch multiple chunks per BLE
        // connection event. sendOtaChunk parks on canSendWriteWithoutResponse
        // when iOS's outgoing buffer fills, so this serial loop won't outrun
        // the link. No per-chunk ATT ack — the firmware's OTA_FINISH SHA
        // check is what catches a dropped chunk.
        let chunkSize = max(64, beginDevice.otaMaxChunkSize)
        var offset = 0
        // #627: the relay path has a drain rate the OC can actually sustain;
        // exceed it and its BLE stack wedges (see fcRelayMaxBytesPerSec). A
        // local OC OTA has no relay and stays uncapped.
        let pumpStart = Date()
        state = .uploading(bytesSent: 0, totalBytes: fileData.count)
        while offset < fileData.count {
            if Task.isCancelled { return }

            // VerifyFailed during the pump? Surface and bail.
            if let st = device?.otaStatus, st.state == .verifyFailed {
                fail(UpdateFailureText.transferRefused(unit, err: st.err, took: Int(st.bytes),
                                                       total: fileData.count))
                device?.sendOtaAbort()
                return
            }

            guard let pumpDevice = device, pumpDevice.isConnected else {
                fail(UpdateFailureText.linkLost(unit, sent: offset, total: fileData.count))
                return
            }

            let end = min(offset + chunkSize, fileData.count)
            let chunk = fileData.subdata(in: offset..<end)
            let isLast = (end == fileData.count)
            do {
                try await pumpDevice.sendOtaChunk(offset: UInt32(offset), data: chunk, isLast: isLast)
            } catch {
                fail(UpdateFailureText.writeFailed(unit, sent: offset, total: fileData.count,
                                                   error: error.localizedDescription))
                device?.sendOtaAbort()
                return
            }
            offset = end
            state = .uploading(bytesSent: offset, totalBytes: fileData.count)

            if targetIsFC, offset < fileData.count {
                let pause = OTATimeouts.fcRelayPaceDelay(
                    bytesSent: offset, elapsed: Date().timeIntervalSince(pumpStart))
                if pause > 0 {
                    try? await Task.sleep(nanoseconds: UInt64(pause * timeScale * 1_000_000_000))
                }
            }
        }

        // ---- 4b. Re-hash the source AFTER the pump ----
        // Splits a `sha_mismatch` into its two very different causes. The
        // device reports the full byte count and contiguous offsets (a drop or
        // reorder fails earlier as bad_offset), so the bytes it received simply
        // differ from the ones we hashed at step 1. Either the buffer we sent
        // FROM changed underneath us during the multi-minute pump —
        // Data(contentsOf:) can memory-map, and a file the OS evicts or
        // re-downloads mid-flight then reads back different — or the transfer
        // itself corrupted them. Hashing the same buffer again answers which:
        // a changed hash indicts the source, an unchanged one indicts the wire.
        let shaAfterPump = Data(SHA256.hash(data: fileData))
        if shaAfterPump != sha {
            fail(UpdateFailureText.fileChanged(
                unit,
                before: sha.prefix(4).map { String(format: "%02x", $0) }.joined(),
                after: shaAfterPump.prefix(4).map { String(format: "%02x", $0) }.joined()))
            device?.sendOtaAbort()
            return
        }

        // ---- 5. OTA_FINISH ----
        state = .verifying
        device?.sendOtaFinish()

        // ---- 6. Wait for status=ready_to_boot (or verify_failed) ----
        // Same story as begin: the FC drains the I2S ring, writes the tail,
        // SHA-256s the whole image and sets the boot partition, with every
        // status hop crossing the relay.  Bench-measured on 2026-07-28 (591.7
        // kB FC image): 15 s expired while the flash was still running — the FC
        // went on to finish, reboot and run the new image, but the app had
        // already declared failure.
        let finishTimeoutS = OTATimeouts.seconds(.finish, targetIsFC: targetIsFC)
        let outcome = await awaitFinish(timeout: finishTimeoutS)
        if outcome != .ready {
            if outcome == .cancelled {
                return   // as at the begin wait: cancel() already reported and aborted
            }
            if let st = device?.otaStatus, st.state == .verifyFailed {
                // Byte count included deliberately: short of the image size means
                // the relay dropped chunks, the full size with a SHA failure means
                // they arrived corrupted. Two very different faults that the error
                // token alone doesn't separate on a rocket with no serial access.
                // A launch during the transfer is refused here, and the board
                // discards what it took: that gets its sentence too (#2157).
                fail(UpdateFailureText.checkFailed(unit, err: st.err, took: Int(st.bytes),
                                                   total: fileData.count))
            } else if outcome == .timedOutVerifying {
                // The device said it was working and then stopped saying
                // anything. Distinct from silence, and the operator should be
                // told which: this one means leave it on.
                fail(UpdateFailureText.checkStalled(unit, timeoutS: Int(finishTimeoutS)))
            } else {
                fail(UpdateFailureText.checkSilent(unit, timeoutS: Int(finishTimeoutS)))
            }
            // Same rule as the begin failures: the session is over on both
            // sides (#1049). Harmless after a verify_failed the firmware has
            // already aborted; decisive after a finish it never answered.
            device?.sendOtaAbort()
            return
        }

        // ---- 7/8. Wait for the reboot round-trip (local OTA only) ----
        // Only the BLE peer's OWN firmware makes it drop the link. On an FC
        // relay the peer is the OC, which doesn't reboot at all — the FC does,
        // behind it — so there is no disconnect to wait for and no reconnect to
        // confirm. Step 9's comment already said as much ("the OC<->app link
        // never drops"); running these two stages anyway just burned the
        // disconnect timeout on every FC flash and made the app look hung
        // during the window when the FC was in fact rebooting normally.
        state = .rebooting
        if !targetIsFC {
            // BLEFleet destroys the BLEDevice on disconnect, so `device == nil`
            // also counts as "disconnected".
            _ = await waitFor(timeout: OTATimeouts.seconds(.disconnect, targetIsFC: targetIsFC)) { [weak self] in
                self?.device == nil || self?.device?.isConnected == false
            }
            // waitFor answers false on cancellation as well as on timeout;
            // only the timeout is a verdict. See cancel().
            if Task.isCancelled { return }

            // After BLEFleet creates a fresh BLEDevice for our peripheralID,
            // self.device starts returning the new instance. The fleet only
            // reconnects this drop because `awaitsRebootReconnect` is true
            // here; any other drop stays down until the user connects.
            let reconnected = await waitFor(timeout: OTATimeouts.seconds(.reconnect, targetIsFC: targetIsFC)) { [weak self] in
                self?.device?.isConnected == true
            }
            if Task.isCancelled { return }
            if !reconnected {
                fail(UpdateFailureText.notBack(
                    unit, timeoutS: Int(OTATimeouts.seconds(.reconnect, targetIsFC: targetIsFC))))
                return
            }
        }

        // ---- 9. Wait for the new version to publish ----
        // OC/local OTA: the device reboots and republishes config_identity on
        // reconnect (fast). FC OTA: the OC<->app link never drops; we wait for
        // the OC to relay the FC's *new* version (fc_identity), which can't
        // arrive until the FC finishes rebooting (~8 s, longer if GNSS bootstrap
        // is slow) and pushes FC_IDENTITY — so give it a much wider window.
        let preFlash = preFlashFirmwareVersion
        let fwTimeout = OTATimeouts.seconds(.fwPublish, targetIsFC: targetIsFC)
        //
        // #1337: success is "the device is running the image we SENT", not
        // "the version string changed". An image built from the same commit as
        // the running one is an ordinary thing to flash — a retry after a
        // failed transfer, a rebuild with no intervening commit, pushing a
        // release onto a board already on it — and it leaves postFw == preFlash
        // on a COMPLETELY successful flash. Comparing against `preFlash` alone
        // read that as a bootloader revert and told the operator their board
        // would not boot the image. Comparing against the image's own version
        // makes the same-build case decidable and narrows the rollback verdict
        // to the one case where it is sound.
        let want = imageVersion
        // "unknown" is what the out computer sends when it holds no FC version
        // (RocketUpdatePlan.isKnown): it is the absence of an answer, never a
        // version to compare. Read as one, "unknown" before and after looked
        // like an unchanged version and so like a rollback.
        _ = await waitFor(timeout: fwTimeout) { [weak self] in
            let fw = (targetIsFC ? self?.device?.fcFirmwareVersion
                                 : self?.device?.firmwareVersion) ?? ""
            guard RocketUpdatePlan.isKnown(fw) else { return false }
            return fw == want || fw != preFlash
        }
        if Task.isCancelled { return }   // see cancel(): a cancelled wait is not a rollback
        let postFw = (targetIsFC ? device?.fcFirmwareVersion
                                 : device?.firmwareVersion) ?? ""
        if !RocketUpdatePlan.isKnown(postFw) {
            // The image went in whole (ready_to_boot) and the device restarted;
            // it just has not said what it runs.
            state = .versionNotReported(sentVersion: want)
        } else if !want.isEmpty && postFw == want {
            // Running what we sent. Conclusive whether or not it moved.
            state = .verified(newVersion: postFw)
        } else if postFw == preFlash {
            // Back on the pre-flash version. Sound as a revert only because
            // the image carried a different one (or carried none we could read).
            state = .rollbackDetected(version: preFlash)
        } else {
            // Neither sent nor previously running. Odd, but it is new — which
            // is what this check called success before #1337.
            state = .verified(newVersion: postFw)
        }
    }

    // MARK: - Wait helpers

    /// Spin-wait for `device.otaStatus.state == expected` (or VerifyFailed,
    /// which fails fast). Polls every 50 ms up to `timeout` seconds. Throws
    /// CancellationError once the task is cancelled — callers return on it.
    /// Reads `device?.otaStatus` directly each iteration so a BLEDevice
    /// reconnect (new instance) is picked up automatically.
    /// What the finish wait ended on. Twin of Kotlin `FinishOutcome`.
    enum FinishOutcome { case ready, verifyFailed, timedOutVerifying, timedOutSilent, cancelled }

    /// Wait for the device to finish, giving it more time whenever it proves
    /// it is still working.
    ///
    /// `timeout` is a NO-PROGRESS budget, not a total: every time the device
    /// reports a state it has not just reported, the budget starts again. A
    /// device that is demonstrably alive is therefore never cut off by a
    /// clock, which is the whole point — the app cannot see inside
    /// `esp_ota_end()`, so the only honest question it can ask is "has this
    /// device said anything lately", not "has it taken too long".
    ///
    /// Works unchanged against firmware that never sends `verifying`: nothing
    /// resets the budget, so it behaves exactly as the old fixed wait did. It
    /// also generalises for free — if the firmware later reports progress
    /// repeatedly during the verify, each report extends the wait with no
    /// change here.
    private func awaitFinish(timeout: TimeInterval) async -> FinishOutcome {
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
        var last = device?.otaStatus.map { ($0.state, $0.bytes) }
        var sawVerifying = last?.0 == .verifying
        var deadline = Date().addingTimeInterval(timeout * timeScale)
        while Date() < deadline {
            if Task.isCancelled { return .cancelled }
            let st = device?.otaStatus
            if st?.state == .readyToBoot { return .ready }
            if st?.state == .verifyFailed { return .verifyFailed }
            let seen = st.map { ($0.state, $0.bytes) }
            if seen?.0 != last?.0 || seen?.1 != last?.1 {
                last = seen
                if st?.state == .verifying { sawVerifying = true }
                deadline = Date().addingTimeInterval(timeout * timeScale)   // alive; start again
                continue
            }
            try? await Task.sleep(nanoseconds: UInt64(OTATimeouts.pollSeconds * timeScale * 1_000_000_000))
        }
        return sawVerifying ? .timedOutVerifying : .timedOutSilent
    }

    private func awaitOtaState(_ expected: OTAStatusUpdate.State, timeout: TimeInterval) async throws {
        struct TimedOut: Error {}
        let deadline = Date().addingTimeInterval(timeout * timeScale)
        while Date() < deadline {
            if Task.isCancelled { throw CancellationError() }
            if let st = device?.otaStatus {
                if st.state == expected { return }
                if st.state == .verifyFailed { throw TimedOut() }
            }
            try await Task.sleep(nanoseconds: UInt64(OTATimeouts.pollSeconds * timeScale * 1_000_000_000))
        }
        throw TimedOut()
    }

    /// Generic predicate-based wait. Returns true if predicate fired before
    /// timeout. 50 ms poll interval. Also returns false once the task is
    /// cancelled — callers check Task.isCancelled before reading a false as a
    /// timeout.
    private func waitFor(timeout: TimeInterval, _ predicate: @MainActor @escaping () -> Bool) async -> Bool {
        let deadline = Date().addingTimeInterval(timeout * timeScale)
        while Date() < deadline {
            if Task.isCancelled { return false }
            if predicate() { return true }
            try? await Task.sleep(nanoseconds: UInt64(OTATimeouts.pollSeconds * timeScale * 1_000_000_000))
        }
        return false
    }
}
