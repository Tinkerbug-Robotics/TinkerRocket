//
//  PyroTestView.swift
//  TinkerRocketApp
//
//  Test-fire a pyro channel with slow-motion video recording.
//

import SwiftUI
import AVFoundation
import Photos
import Combine
// MARK: - State Machine

enum PyroTestState {
    case idle
    case countdown
    case recording
    case done
}

/// What a failed recording does to a pyro test, by when it fails.
///
/// A failure used to end the test on the spot, wherever it came. After the
/// fire that skipped the end of the post-fire window: the base-station
/// continuity re-test was never sent, and the rocket logging T-5 started
/// stayed on until the screen was closed.
enum RecordingFailureStep: Equatable {
    /// Before T-0: the test ends with no fire. Stop the logging T-5 started.
    case endBeforeFire
    /// After the fire, with the post-fire window still running: let the
    /// window run out. Its end stops the logging (so the log still covers
    /// the fire), sends the continuity re-test, and then goes to the done
    /// screen, since there is no recording left to wait on.
    case finishPostFireWindow
    /// The window has already ended and was waiting on this recording.
    /// Also a recording stopped by SAFE, as before.
    case showDone

    static func forFailure(in state: PyroTestState,
                           postFireSecondsLeft: Int) -> RecordingFailureStep {
        switch state {
        case .countdown:
            return .endBeforeFire
        case .recording where postFireSecondsLeft > 0:
            return .finishPostFireWindow
        default:
            return .showDone
        }
    }
}

/// The stand-back answer after a fire over LoRa: whether it is safe to walk up.
/// Only `fired` is green. Android twin: `PyroTestFire.Verdict` / `verdictOf`;
/// the same rules and the same texts.
enum PyroFireVerdict: Equatable {
    /// Present right before the fire, open after it: it fired.
    case fired
    /// Open, but not seen present right before the fire: it may have been open
    /// all along, with a loose igniter lead for example.
    case maybeOpenBefore
    case stillPresent
    case noReading
    case linkLost

    /// `before` is what the channel read right before the fire, `after` what it
    /// reads now. The change from present to open is the proof: a channel can
    /// be open all along, and a re-test lost on the air leaves the reading from
    /// before the fire.
    static func of(liveAndSameRocket: Bool,
                   before: BLEDevice.PyroContinuity,
                   after: BLEDevice.PyroContinuity) -> PyroFireVerdict {
        guard liveAndSameRocket else { return .linkLost }
        switch after {
        case .open:              return before == .present ? .fired : .maybeOpenBefore
        case .present:           return .stillPresent
        case .untested, .noData: return .noReading
        }
    }

    var text: String {
        switch self {
        case .fired:
            return "Continuity gone — charge fired"
        case .maybeOpenBefore:
            return "COULD NOT CONFIRM — the channel may have been open before the fire. "
                + "Treat the charge as LIVE; do not approach."
        case .stillPresent:
            return "CONTINUITY STILL PRESENT — charge may not have fired. Treat it as LIVE."
        case .noReading:
            return "COULD NOT CONFIRM — no fresh continuity reading. Treat the charge as LIVE; do not approach."
        case .linkLost:
            return "COULD NOT CONFIRM — rocket link lost. Treat the charge as LIVE; do not approach."
        }
    }
}

// MARK: - Tick Counter (ObservableObject so SwiftUI can observe it)

@MainActor
class TickCounter: ObservableObject {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    @Published var tick: UInt = 0
    private var timer: Timer?

    func start() {
        stop()
        tick = 0
        timer = Timer.scheduledTimer(withTimeInterval: 1.0, repeats: true) { [weak self] _ in
            // Bind an immutable local here (in the timer's nonisolated closure)
            // so the Task captures a `let`, not the mutable `[weak self]` var —
            // referencing the captured var inside the concurrent Task is a Swift 6
            // error.
            guard let self else { return }
            Task { @MainActor in
                self.tick += 1
            }
        }
    }

    func stop() {
        timer?.invalidate()
        timer = nil
    }
}

// MARK: - View

struct PyroTestView: View {
    @ObservedObject var device: BLEDevice
    let channel: Int
    @Environment(\.dismiss) var dismiss

    @StateObject private var ticker = TickCounter()

    @State private var state: PyroTestState = .idle
    @State private var secondsRemaining: Int = 10
    @State private var recordSecondsRemaining: Int = 10
    @State private var cameraRecording = false
    @State private var startedLoggingForTest = false  // #385: only stop what we started
    /// Outcome of THIS run's recording: nil while the save is still in
    /// flight, then saved/failed (#838 item 2).
    ///
    /// This was a plain `videoSaved: Bool` that startCountdown() forgot to
    /// reset, and the .done branch keyed its icon and headline purely off it.
    /// Run a test that records and saves, then tap FIRE again without leaving
    /// the screen and hit an abort at T-0: the screen showed a green
    /// checkmark and "Video Saved" for a run in which nothing was saved.
    ///
    /// A Bool cannot be made honest by resetting it either — false renders
    /// "Video save failed", which is equally untrue of a run whose save has
    /// not come back yet. Three states, so the screen can say "saving".
    @State private var videoOutcome: VideoOutcome?
    @State private var errorMessage: String?
    // True once the fire command actually went out this test — the done-state
    // continuity verdict must not render for a test that never fired (guard
    // failure, video error before T-0).
    @State private var firedThisTest = false
    // The re-test after this run's fire was refused. No reading came after the
    // fire, and what the rocket still reports is from before it.
    @State private var retestRefused = false
    // What the channel read right before this run's fire. Open after it means
    // that the charge fired only if this is .present.
    @State private var continuityAtFire: BLEDevice.PyroContinuity = .noData
    // BS path: the rocket this test was opened FOR, latched on appear. The
    // #390 focus self-heal can re-pin a stale focus to a DIFFERENT rocket
    // that is still on the air — without the latch, a fire tapped for rocket
    // A could relay to rocket B mid-countdown, and the done-screen verdict
    // could be computed from rocket B's telemetry. The fire guard and the
    // verdict both require focus to still equal this.
    @State private var latchedTargetRID: UInt8?

    @State private var camera = SlowMoCameraManager()

    // Path-aware (#297 fail-safe included): direct link reads the "ps" cont
    // bit; a base-station link reads the relayed sensor-health scorecard —
    // the LoRa downlink carries no pyro_status byte. Four-state, so "no
    // reading" can never render as a measured open circuit.
    private var continuity: BLEDevice.PyroContinuity {
        device.pyroContinuity(channel: channel)
    }

    var body: some View {
        ZStack {
            // Camera preview (full screen)
            CameraPreviewView(session: camera.session)
                .ignoresSafeArea()

            // Dark overlay for readability
            Color.black.opacity(0.3)
                .ignoresSafeArea()

            VStack {
                // Top bar
                topBar

                Spacer()

                // Center countdown
                centerDisplay

                Spacer()

                // Bottom fire/safe button
                bottomControls
            }
            .padding()
        }
        .onChange(of: ticker.tick) { _ in
            switch state {
            case .countdown:
                secondsRemaining -= 1
                // Start recording + logging at T-5
                if secondsRemaining == 5 {
                    // #385: cmd 23 is a TOGGLE — the blind send used to STOP
                    // logging right before the fire when a session was already
                    // running (fire event not recorded), then restart it after.
                    // Only start if the rocket isn't logging, and only stop
                    // afterwards if we were the ones who started it.
                    // setRocketLoggingForTest routes per path: BS links relay
                    // a desired-state cmd 23 to the rocket, because the BS's
                    // own toggle keys off its CSV state and can invert.
                    if !device.telemetry.rocketLoggingActive {
                        device.setRocketLoggingForTest(on: true)
                        startedLoggingForTest = true
                    }
                    let recordingStarted = camera.startRecording { url, error in
                        if let url = url {
                            saveToPhotoLibrary(url: url)
                        } else {
                            DispatchQueue.main.async {
                                videoOutcome = .failed
                                errorMessage = error?.localizedDescription ?? "Recording failed"
                                switch RecordingFailureStep.forFailure(
                                    in: state,
                                    postFireSecondsLeft: recordSecondsRemaining) {
                                case .endBeforeFire:
                                    // No fire. Stop the logging T-5 started as
                                    // well: it used to stay on until the
                                    // screen closed.
                                    stopRecordingAndLogging()
                                    state = .done
                                    ticker.stop()
                                case .finishPostFireWindow:
                                    // The fire has gone out. Keep the window
                                    // running; its end stops the logging,
                                    // sends the continuity re-test, and goes
                                    // to the done screen, because no recording
                                    // is left to wait on.
                                    cameraRecording = false
                                case .showDone:
                                    state = .done
                                    ticker.stop()
                                }
                            }
                        }
                    }
                    // No camera to record with (the simulator, or camera
                    // access denied): the countdown and the fire go ahead
                    // without video. No REC badge, and the done screen says
                    // no video was recorded instead of waiting for a save
                    // that will never come.
                    cameraRecording = recordingStarted
                    if !recordingStarted {
                        videoOutcome = .notRecorded
                    }
                }
                // Fire at T-0
                if secondsRemaining <= 0 {
                    // #292: re-check the link at the fire instant. sendPyroFire
                    // silently no-ops when disconnected, so without this the UI
                    // would advance to recording and report success for a command
                    // that was never sent. On a base-station link the same check
                    // covers the LoRa leg: a stale relay (or no focused rocket)
                    // means the uplink would be queued blind into silence. On a
                    // direct link it covers a rocket that takes no command now:
                    // the fire would wait there and go off later.
                    guard device.pyroCommandPathReady else {
                        errorMessage = Self.pathNotReadyText(device)
                        // Recording and rocket logging started at T-5; this
                        // path used to `return` without stopping either, so an
                        // aborted test left the camera rolling until the
                        // operator navigated away — and with nothing to end the
                        // recording, no save verdict ever arrived.
                        stopRecordingAndLogging()
                        state = .done
                        ticker.stop()
                        return
                    }
                    // BS path: the fire relays to whatever rocket is focused
                    // NOW — abort if that is no longer the rocket this test
                    // was opened for (the #390 self-heal can re-pin).
                    if device.isBaseStation,
                       device.focusRocketID != latchedTargetRID {
                        errorMessage = "Focused rocket changed — no fire command sent"
                        stopRecordingAndLogging()
                        state = .done
                        ticker.stop()
                        return
                    }
                    // Rail re-check at the fire instant, DIRECT links only
                    // (a BS link has no rail signal — see the FIRE button
                    // gate): with the FC powered off the OC refuses cmd 36
                    // (a queued fire would deliver at the next power-on), so
                    // sending could only be refused. Abort through the SAFE
                    // path — it stops the camera and any logging this test
                    // started — and land in .idle, where errorMessage is
                    // displayed.
                    guard device.isBaseStation || device.telemetry.pwr_pin_on else {
                        safeRocket()
                        errorMessage = "Rocket power is off — no fire command sent"
                        return
                    }
                    // From the last frame itself: `pyroCommandPathReady` just
                    // said that it is recent. Not `continuity`, whose freshness
                    // is renewed only every 2 s: right after a gap in the
                    // frames it still says .noData, and a good fire could then
                    // never be confirmed.
                    continuityAtFire = device.telemetry.pyroContinuity(
                        channel: channel, viaRelay: device.isBaseStation)
                    device.sendPyroFire(channel: UInt8(channel))
                    firedThisTest = true
                    state = .recording
                    recordSecondsRemaining = 5
                }
            case .recording:
                recordSecondsRemaining -= 1
                if recordSecondsRemaining <= 0 {
                    ticker.stop()
                    if startedLoggingForTest {
                        device.setRocketLoggingForTest(on: false)
                        startedLoggingForTest = false
                    }
                    camera.stopRecording()
                    // Stand-back confirmation on the LoRa path: the uplink is
                    // blind (#285) and the downlink has no fired bit, so
                    // re-test continuity — a fired charge burns the match
                    // open (CONT → OPEN). CONT still present is the one
                    // answer that must reach the operator before anyone
                    // approaches. The done screen renders the verdict.
                    // Latch check: if focus re-pinned to a different rocket
                    // since the fire, skip — the re-test would momentarily
                    // ARM that other rocket, and the verdict already renders
                    // could-not-confirm on a focus mismatch.
                    if device.isBaseStation,
                       device.focusRocketID == latchedTargetRID {
                        device.sendPyroContTest(channel: UInt8(channel))
                    }
                    // A recorded test reaches .done when its save comes back
                    // (saveToPhotoLibrary). With no camera, or a recording
                    // that already failed during the window, there is no save
                    // to wait for, so go there now — otherwise the screen
                    // sits on the post-fire countdown at 0s for good.
                    if !cameraRecording {
                        state = .done
                    }
                }
            default:
                ticker.stop()
            }
        }
        .onChange(of: device.pyroTestRefusal) { refusal in
            // Authoritative backstop: the OC refused an actual fire command.
            // The gates above catch a rail that is off, but not every reason
            // is one the phone can see first (a pack too high for the board),
            // so abort through the SAFE path and say why.
            guard let refusal, refusal.cmd == 36,
                  refusal.channel == UInt8(channel) else { return }
            switch state {
            case .countdown, .recording:
                safeRocket()
            case .done where firedThisTest:
                // A board that was busy says so late, after the post-fire
                // window: this run is over, but its fire never happened, and
                // an open channel is no sign of one.
                continuityAtFire = .noData
            default:
                return
            }
            errorMessage = PyroTestRefusal.fireRefusalText(reason: refusal.reason)
        }
        .onChange(of: device.contTestRefusal) { refusal in
            if firedThisTest, refusal?.channel == UInt8(channel) { retestRefused = true }
        }
        .onAppear {
            camera.configure()
            // Latch which rocket this test is FOR (BS path; nil on direct
            // links) before anything is sent — the fire guard and the done
            // verdict compare live focus against this.
            latchedTargetRID = device.focusRocketID
            device.sendPyroContTest(channel: UInt8(channel))
        }
        .onDisappear {
            cancelAll()
            camera.stop()
        }
        .statusBarHidden()
    }

    // MARK: - Top Bar

    private var topBar: some View {
        HStack {
            // Channel + continuity
            HStack(spacing: 8) {
                Text("Pyro CH \(channel)")
                    .font(.headline.weight(.bold))
                    .foregroundColor(.white)

                // Fire path indicator: this test goes BS → LoRa → rocket, so
                // the operator knows BLE range to the rocket is NOT required.
                if device.isBaseStation {
                    Text("VIA LoRa")
                        .font(.caption2.weight(.bold))
                        .foregroundColor(.white)
                        .padding(.horizontal, 6)
                        .padding(.vertical, 2)
                        .background(Color.blue.opacity(0.8))
                        .cornerRadius(4)
                }

                HStack(spacing: 4) {
                    if device.contTestPending(channel: UInt8(channel)) {
                        ProgressView().controlSize(.mini).tint(.white)
                        Text("TESTING")
                            .font(.caption.weight(.bold))
                            .foregroundColor(.white)
                    } else {
                        PyroContinuityBadge(state: continuity, dotSize: 10)
                    }
                }
            }

            Spacer()

            Button {
                cancelAll()
                dismiss()
            } label: {
                Image(systemName: "xmark.circle.fill")
                    .font(.title2)
                    .foregroundColor(.white.opacity(0.8))
            }
        }
        .padding(.top, 20)
    }

    // MARK: - Center Display

    @ViewBuilder
    private var centerDisplay: some View {
        switch state {
        case .idle:
            if let error = errorMessage {
                Text(error)
                    .font(.headline)
                    .foregroundColor(.red)
                    .multilineTextAlignment(.center)
            }

        case .countdown:
            VStack(spacing: 8) {
                if cameraRecording {
                    HStack(spacing: 6) {
                        Circle()
                            .fill(Color.red)
                            .frame(width: 10, height: 10)
                        Text("REC")
                            .font(.caption.weight(.bold))
                            .foregroundColor(.red)
                    }
                }
                Text("FIRING IN")
                    .font(.title3.weight(.bold))
                    .foregroundColor(.white.opacity(0.7))
                Text("\(secondsRemaining)")
                    .font(.system(size: 120, weight: .bold, design: .rounded))
                    .foregroundColor(.white)
            }

        case .recording:
            VStack(spacing: 8) {
                HStack(spacing: 8) {
                    if cameraRecording {
                        Circle()
                            .fill(Color.red)
                            .frame(width: 12, height: 12)
                        Text("REC")
                            .font(.title3.weight(.bold))
                            .foregroundColor(.red)
                    } else {
                        // No camera: never show REC for a video that is not
                        // being recorded.
                        Image(systemName: "video.slash.fill")
                            .font(.title3.weight(.bold))
                            .foregroundColor(.white.opacity(0.7))
                        Text("NO VIDEO")
                            .font(.title3.weight(.bold))
                            .foregroundColor(.white.opacity(0.7))
                    }
                }
                Text("\(recordSecondsRemaining)s")
                    .font(.system(size: 80, weight: .bold, design: .rounded))
                    .foregroundColor(.white)
            }

        case .done:
            VStack(spacing: 12) {
                // Keyed off THIS run's outcome only.  nil means the save is
                // still in flight — an abort at T-0 stops a recording that
                // began at T-5, and its save lands a moment later.
                Image(systemName: videoOutcome.iconName)
                    .font(.system(size: 60))
                    .foregroundColor(videoOutcome.tint)
                Text(videoOutcome.headline)
                    .font(.title2.weight(.bold))
                    .foregroundColor(.white)

                if let error = errorMessage {
                    Text(error)
                        .font(.subheadline)
                        .foregroundColor(.red)
                        .multilineTextAlignment(.center)
                }

                // Stand-back verdict from the post-fire continuity re-test
                // (LoRa path only — direct-link operators are in BLE range
                // and re-test from the settings row as before).
                //
                // The green "charge fired" line requires POSITIVE evidence:
                // a live stream, the same focused rocket the test was opened
                // for, and a measured no-continuity reading (SH_BAD) on a
                // channel that read present right before the fire. Absence
                // of data must never read as success — a stale relay, an
                // undelivered re-test (health still DEGRADED/NA), a dropped
                // BLE link, or a swapped focus all collapse `continuity` to
                // false, and rendering green from any of those is exactly
                // the held-over-safe display #297 exists to prevent, in the
                // one screen that gates walking up on a live charge.
                if device.isBaseStation && firedThisTest {
                    if device.contTestPending(channel: UInt8(channel)) {
                        HStack(spacing: 6) {
                            ProgressView().controlSize(.small).tint(.white)
                            Text("Re-testing continuity…")
                                .font(.subheadline)
                                .foregroundColor(.white.opacity(0.8))
                        }
                    } else {
                        pyroFireVerdict
                    }
                }
            }
        }
    }

    /// The reading the verdict may use. After a refused re-test the rocket still
    /// reports the one from before the fire, which says nothing about the charge
    /// now. Android twin: `PyroTestFire.verdict`.
    static func readingAfterFire(_ reported: BLEDevice.PyroContinuity,
                                 retestRefused: Bool) -> BLEDevice.PyroContinuity {
        retestRefused ? .noData : reported
    }

    /// Post-fire verdict, BS/LoRa path: see `PyroFireVerdict`.
    ///
    /// Reads the MEASURED continuity (via pyroContinuity), not the config-gated
    /// go/no-go bits: a ground test is routinely run on a channel that isn't
    /// armed for this flight, and those bits report NA for it forever — which
    /// used to make every such test end in "could not confirm" no matter what
    /// the wire actually measured.
    private var pyroFireVerdict: some View {
        let verdict = PyroFireVerdict.of(
            liveAndSameRocket: device.isConnected
                && device.effectiveDataStatus == .live
                && device.focusRocketID == latchedTargetRID,
            before: continuityAtFire,
            after: Self.readingAfterFire(continuity, retestRefused: retestRefused))
        return Text(verdict.text)
            .font(.subheadline.weight(verdict == .fired ? .semibold : .bold))
            .foregroundColor(verdict == .fired ? .green : .orange)
            .multilineTextAlignment(.center)
    }

    // MARK: - Bottom Controls

    private var bottomControls: some View {
        VStack(spacing: 16) {
            switch state {
            case .idle, .done:
                // Rail gate, DIRECT links only: the OC refuses cmd 36 while
                // the FC rail is off (a queued fire would deliver at the next
                // power-on), so a live FIRE button would only ever be refused.
                // Mirrors the Settings entry buttons; also covers the rail
                // dropping while this cover is already up. A base-station
                // link has no rail signal — the relay TelemetryData never
                // sets pwr_pin_on (the LoRa packet doesn't carry it), so
                // gating on it there would disable the stand-back test
                // permanently; the rocket's own LoRa cmd-36 refusal and the
                // pyroCommandPathReady freshness check guard that path.
                let railOff = !device.isBaseStation && !device.telemetry.pwr_pin_on
                // A rocket that sends a file, or nothing at all, takes no
                // command now: a fire would wait there and go off later.
                let pathBlock = device.pyroPathBlock
                // Two rockets answering to the focused rocket ID would both
                // take a relayed fire (sendPyroFire refuses it as well).
                let idShared = device.focusedRocketIDShared
                let canFire = device.isConnected && pathBlock == nil && !railOff && !idShared
                Button(action: startCountdown) {
                    Text("FIRE")
                        .font(.title2.weight(.heavy))
                        .foregroundColor(.white)
                        .frame(width: 140, height: 140)
                        .background(Circle().fill(canFire ? Color.red : Color.gray))
                }
                .disabled(!canFire)
                if let pathBlock {
                    Label(pathBlock.text, systemImage: pathBlock.symbolName)
                        .font(.headline)
                        .foregroundColor(.orange)
                } else if railOff {
                    Label("Rocket power is off", systemImage: "bolt.slash")
                        .font(.headline)
                        .foregroundColor(.orange)
                }
                if idShared {
                    Label("Two boards may be using this board ID — pyro testing is blocked",
                          systemImage: "exclamationmark.triangle.fill")
                        .font(.headline)
                        .foregroundColor(.red)
                        .multilineTextAlignment(.center)
                }

            case .countdown:
                Button(action: safeRocket) {
                    Text("SAFE")
                        .font(.title2.weight(.heavy))
                        .foregroundColor(.white)
                        .frame(width: 140, height: 140)
                        .background(Circle().fill(Color.green))
                }

            case .recording:
                Text(cameraRecording ? "Recording..." : "Fire command sent")
                    .font(.headline)
                    .foregroundColor(.white.opacity(0.7))
            }
        }
        .padding(.bottom, 30)
    }

    // MARK: - Actions

    /// Why no fire went out at T-0 when `pyroCommandPathReady` said no.
    /// Android twin: `PyroTestFire.pathNotReadyText`; the same texts.
    static func pathNotReadyText(_ device: BLEDevice) -> String {
        if let block = device.pyroPathBlock { return block.noFireText }
        return device.isBaseStation
            ? "Rocket LoRa link not ready — no fire command sent"
            : "Link lost before fire — no fire command sent"
    }

    private func startCountdown() {
        // FIRE can be up to 2 s behind a link that just went quiet.
        guard device.pyroPathBlock == nil else {
            device.refreshPyroPathBlock()   // draws it disabled, with the reason
            return
        }
        errorMessage = nil
        firedThisTest = false
        retestRefused = false
        continuityAtFire = .noData
        // Per-run, like errorMessage and firedThisTest.  Leaving this set was
        // the whole of #838 item 2: a second test that aborted still wore the
        // first one's green checkmark.
        videoOutcome = nil
        // Per-run as well. The end of the post-fire window stops the camera
        // but leaves this set, so a second test on the same screen showed
        // REC from T-10, five seconds before its recording starts. FIRE is
        // only offered once the last recording has stopped.
        cameraRecording = false
        state = .countdown
        secondsRemaining = 10
        ticker.start()
    }

    private func safeRocket() {
        ticker.stop()
        stopRecordingAndLogging()
        state = .idle
        secondsRemaining = 10
    }

    /// End whatever T-5 started: the camera, and rocket logging if THIS test
    /// turned it on.
    ///
    /// Shared by safeRocket and the T-0 abort paths, which used to `return`
    /// without doing either — leaving the camera rolling until the operator
    /// navigated away, and leaving no way for a save verdict to arrive
    /// (#838 item 2). #560 is why the logging half is conditional: cmd 23 is
    /// a TOGGLE, and blind-toggling here stopped an operator's pre-existing
    /// session. The camera stops regardless.
    ///
    /// The two halves are checked separately: with no camera, T-5 starts the
    /// logging but no recording, and that logging must still be stopped.
    private func stopRecordingAndLogging() {
        if startedLoggingForTest {
            device.setRocketLoggingForTest(on: false)
            startedLoggingForTest = false
        }
        if cameraRecording {
            camera.stopRecording()
            cameraRecording = false
        }
    }

    private func saveToPhotoLibrary(url: URL) {
        PHPhotoLibrary.requestAuthorization(for: .addOnly) { status in
            guard status == .authorized else {
                DispatchQueue.main.async {
                    videoOutcome = .failed
                    errorMessage = "Photo library access denied"
                    state = .done
                }
                return
            }
            PHPhotoLibrary.shared().performChanges {
                PHAssetChangeRequest.creationRequestForAssetFromVideo(atFileURL: url)
            } completionHandler: { success, error in
                try? FileManager.default.removeItem(at: url)
                DispatchQueue.main.async {
                    videoOutcome = success ? .saved : .failed
                    if !success {
                        errorMessage = error?.localizedDescription ?? "Save failed"
                    }
                    state = .done
                }
            }
        }
    }

    private func cancelAll() {
        ticker.stop()
        // #560: only stop logging if THIS test started it (see safeRocket) —
        // otherwise navigating away / dismissing mid-test toggles off an
        // operator's pre-existing log. Stop the camera regardless.
        stopRecordingAndLogging()
    }
}

/// What became of a pyro test's video recording (#838 item 2).
///
/// Deliberately three states, not a Bool. `PyroTestView` keyed its finished
/// screen off a `videoSaved: Bool` that `startCountdown()` never reset, so a
/// second test that aborted at T-0 still wore the first test's green
/// checkmark and "Video Saved". Resetting the Bool would not have fixed it:
/// `false` renders "Video save failed", which is equally untrue of a run
/// whose save simply has not come back yet — and an abort at T-0 stops a
/// recording that began at T-5, so that window is real.
enum VideoOutcome: Equatable {
    case saved
    case failed
    /// No camera to record with (the simulator, or camera access denied).
    /// The test still counts down and fires; there is just no video.
    case notRecorded
}

extension Optional where Wrapped == VideoOutcome {
    /// nil = still saving.
    var headline: String {
        switch self {
        case .some(.saved):       return "Video Saved"
        case .some(.failed):      return "Video save failed"
        case .some(.notRecorded): return "No video — camera unavailable"
        case .none:               return "Saving video…"
        }
    }

    var iconName: String {
        switch self {
        case .some(.saved):       return "checkmark.circle.fill"
        case .some(.failed):      return "exclamationmark.circle.fill"
        case .some(.notRecorded): return "video.slash.fill"
        case .none:               return "arrow.triangle.2.circlepath"
        }
    }

    var tint: Color {
        switch self {
        case .some(.saved):       return .green
        case .some(.failed):      return .orange
        case .some(.notRecorded): return .orange
        case .none:               return .secondary
        }
    }
}

// MARK: - Continuity Badge (shared by the test view and the pyro cards)

/// A channel's continuity. Red is reserved for a MEASURED open circuit; the
/// absence of a reading is grey and says so.
struct PyroContinuityBadge: View {
    private let text: String
    private let color: Color
    /// Only a real measurement gets a filled status dot; an absent reading gets
    /// a hollow one, so the two never look alike.
    private let measured: Bool
    private let dotSize: CGFloat
    private let font: Font

    /// On a tile and on a channel's page. The default font suits the compact
    /// tiles; a row beside a body-size label has its own.
    init(reading: PyroReading, font: Font = .caption2.weight(.bold)) {
        text = reading.text
        switch reading.tone {
        case .good:    color = .green
        case .bad:     color = .red
        case .caution: color = .orange
        case .quiet:   color = .secondary
        }
        measured = reading.measured
        dotSize = 8
        self.font = font
    }

    /// On the test screen: the measurement itself.
    init(state: BLEDevice.PyroContinuity, dotSize: CGFloat = 8) {
        switch state {
        case .present:  (text, color) = (PyroReading.closed, .green)
        case .open:     (text, color) = (PyroReading.open, .red)
        case .untested: (text, color) = (PyroReading.notRead, .secondary)
        case .noData:   (text, color) = (PyroReading.notRead, Color(.tertiaryLabel))
        }
        measured = state == .present || state == .open
        self.dotSize = dotSize
        font = .caption2.weight(.bold)
    }

    var body: some View {
        HStack(spacing: 4) {
            Group {
                if measured { Circle().fill(color) } else { Circle().strokeBorder(color, lineWidth: 1.5) }
            }
            .frame(width: dotSize, height: dotSize)
            Text(text)
                .font(font)
                .foregroundColor(color)
                .fixedSize(horizontal: false, vertical: true)
        }
    }
}

// MARK: - Slow-Mo Camera Manager

class SlowMoCameraManager: NSObject, AVCaptureFileOutputRecordingDelegate {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    let session = AVCaptureSession()
    private let movieOutput = AVCaptureMovieFileOutput()
    private var completion: ((URL?, Error?) -> Void)?
    private var configured = false

    func configure() {
        guard !configured else { return }
        configured = true

        session.beginConfiguration()
        session.sessionPreset = .inputPriority

        // Video input
        guard let device = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back),
              let input = try? AVCaptureDeviceInput(device: device),
              session.canAddInput(input) else {
            session.commitConfiguration()
            return
        }
        session.addInput(input)

        // Audio input
        if let audioDevice = AVCaptureDevice.default(for: .audio),
           let audioInput = try? AVCaptureDeviceInput(device: audioDevice),
           session.canAddInput(audioInput) {
            session.addInput(audioInput)
        }

        // Movie output
        if session.canAddOutput(movieOutput) {
            session.addOutput(movieOutput)
        }

        // Configure slow-motion (find highest frame rate format)
        configureSlowMo(device: device)

        session.commitConfiguration()

        DispatchQueue.global(qos: .userInitiated).async {
            self.session.startRunning()
        }
    }

    private func configureSlowMo(device: AVCaptureDevice) {
        var bestFormat: AVCaptureDevice.Format?
        var bestFrameRate: Float64 = 0

        for format in device.formats {
            let dimensions = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
            // Prefer 1080p or higher for quality
            guard dimensions.height >= 720 else { continue }

            for range in format.videoSupportedFrameRateRanges {
                if range.maxFrameRate > bestFrameRate {
                    bestFrameRate = range.maxFrameRate
                    bestFormat = format
                }
            }
        }

        guard let format = bestFormat else { return }

        do {
            try device.lockForConfiguration()
            device.activeFormat = format
            device.activeVideoMinFrameDuration = CMTime(value: 1, timescale: CMTimeScale(bestFrameRate))
            device.activeVideoMaxFrameDuration = CMTime(value: 1, timescale: CMTimeScale(bestFrameRate))
            device.unlockForConfiguration()
            print("Slow-mo configured: \(bestFrameRate) fps")
        } catch {
            print("Failed to configure slow-mo: \(error)")
        }
    }

    /// True when the movie output is in the session and has an active,
    /// enabled video connection. configure() returns early when there is no
    /// camera input (the simulator, or camera access denied), so the output
    /// is never added, and AVCaptureMovieFileOutput.startRecording then
    /// raises an Objective-C exception ("No active/enabled connections")
    /// that aborts the app.
    var canRecord: Bool {
        guard session.outputs.contains(movieOutput),
              let connection = movieOutput.connection(with: .video) else {
            return false
        }
        return connection.isActive && connection.isEnabled
    }

    /// Starts a recording and returns true, or returns false without
    /// recording when there is no camera to record with (see canRecord).
    /// On false the completion is never called.
    func startRecording(completion: @escaping (URL?, Error?) -> Void) -> Bool {
        guard canRecord else { return false }
        self.completion = completion
        let tempURL = FileManager.default.temporaryDirectory
            .appendingPathComponent(UUID().uuidString)
            .appendingPathExtension("mov")
        movieOutput.startRecording(to: tempURL, recordingDelegate: self)
        return true
    }

    func stopRecording() {
        if movieOutput.isRecording {
            movieOutput.stopRecording()
        }
    }

    func stop() {
        if session.isRunning {
            session.stopRunning()
        }
    }

    // AVCaptureFileOutputRecordingDelegate
    func fileOutput(_ output: AVCaptureFileOutput,
                    didFinishRecordingTo outputFileURL: URL,
                    from connections: [AVCaptureConnection],
                    error: Error?) {
        DispatchQueue.main.async {
            self.completion?(error == nil ? outputFileURL : nil, error)
            self.completion = nil
        }
    }
}

// MARK: - Camera Preview (UIViewRepresentable)

struct CameraPreviewView: UIViewRepresentable {
    let session: AVCaptureSession

    func makeUIView(context: Context) -> UIView {
        let view = UIView(frame: .zero)
        let previewLayer = AVCaptureVideoPreviewLayer(session: session)
        previewLayer.videoGravity = .resizeAspectFill
        view.layer.addSublayer(previewLayer)
        context.coordinator.previewLayer = previewLayer
        return view
    }

    func updateUIView(_ uiView: UIView, context: Context) {
        DispatchQueue.main.async {
            context.coordinator.previewLayer?.frame = uiView.bounds
        }
    }

    func makeCoordinator() -> Coordinator { Coordinator() }

    class Coordinator {
        // The swiftlang/swift#87316 workaround, see BLEFleet.
        nonisolated deinit {}

        var previewLayer: AVCaptureVideoPreviewLayer?
    }
}
