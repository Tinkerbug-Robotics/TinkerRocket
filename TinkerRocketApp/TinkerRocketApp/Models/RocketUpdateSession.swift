//
//  RocketUpdateSession.swift
//  TinkerRocketApp
//
//  Updates a rocket's out computer and flight computer in one run, from one
//  pair of images (docs/plans/rocket-firmware-bundle.md). Android twin:
//  core/session RocketUpdateSession.kt.
//
//  Each transfer is an ordinary OTASession run, the fleet's own for this
//  peripheral: that session is what the fleet's reboot reconnect keys on
//  (BLEFleet.rebootReconnectExpected), so an out-computer flash inside a
//  rocket update comes back exactly as a single one does. What this adds is
//  what a person had to know to do it by hand:
//
//    - the order (RocketUpdatePlan.steps): out computer first on an upgrade,
//      flight computer first on a downgrade;
//    - powering the flight computer on, which the out computer's restart
//      turns off, and waiting until it can take an image;
//    - waiting for each new image to confirm itself before the next step can
//      restart it: the out computer confirms at its first telemetry to the
//      phone, the flight computer after 10 s of flight loop with its link to
//      the out computer proven (#1123). A flight computer cut off before that
//      boots its previous image next time. Firmware that reports it
//      ("fc_identity" "oc_ok" / "fc_ok", Phase 3) is waited for; older
//      firmware gets a fixed wait;
//    - holding every settings send while the two disagree (RocketUpdateStore
//      and ActiveRocketSyncer.settingsHold);
//    - checking at the end that both run the versions sent, and putting the
//      rail back the way it was.
//

import Combine
import Foundation

/// What a rocket update needs from the connected rocket: the OTA surface plus
/// the flight computer's power and readiness.
protocol RocketUpdateLink: OTALink {
    var unitID: String { get }
    /// Telemetry has arrived on this connection, so the fields below are the
    /// rocket's and not defaults (#377).
    var hasReceivedTelemetry: Bool { get }
    /// The flight computer's rail.
    var pwrPinOn: Bool { get }
    /// The flight computer can take an image now: its flight loop runs, or it
    /// waits in rescue mode. During setup_fc() nothing serves the relay.
    var flightComputerServesUpdates: Bool { get }
    /// Whether each computer's running image has confirmed itself; nil when
    /// its firmware does not say (BLEDevice).
    var ocImageConfirmed: Bool? { get }
    var fcImageConfirmed: Bool? { get }
    func sendPowerState(railOn: Bool)
}

extension BLEDevice: RocketUpdateLink {
    var pwrPinOn: Bool { telemetry.pwr_pin_on }

    var flightComputerServesUpdates: Bool {
        guard hasReceivedTelemetry, telemetry.pwr_pin_on else { return false }
        if telemetry.fc_boot_step == TelemetryData.FcBootStep.rescue.rawValue { return true }
        // The rule SettingsAccess uses for "running": INITIALIZATION is the
        // out computer's zeroed state until the flight loop sends a frame, and
        // a boot step rides only the boot window.
        return telemetry.state != "INITIALIZATION" && telemetry.fc_boot_step == nil
    }
}

@MainActor
final class RocketUpdateSession: ObservableObject {

    // See RocketUpdateStore: the #87316 workaround.
    nonisolated deinit {}

    enum Phase: Equatable {
        case idle
        /// Sending `computer`'s image: step `step` of `of`. The transfer's own
        /// progress is the OTASession's state.
        case flashing(RocketComputer, step: Int, of: Int)
        /// Powering the flight computer on, or waiting until it can take an
        /// image.
        case startingFlightComputer
        /// A new image is confirming itself; nothing may restart its computer.
        case confirming(RocketComputer)
        /// Both computers run the versions sent.
        case done(RocketUpdateTarget)
        case failed(String)
    }

    @Published private(set) var phase: Phase = .idle

    /// The fleet's OTA session for this peripheral.
    let ota: OTASession

    /// Seconds the flight computer gets to report in after a power-on: a
    /// healthy boot is about 25 s, the longest normal one about 50 s
    /// (fc-rescue-mode.md).
    static let flightComputerStartSeconds: TimeInterval = 90
    /// A flight computer that runs and takes updates but has reported no
    /// version for this long has none to report, and the run goes on without
    /// one: the image it gets next reports its own. A normal image reports on
    /// its first poll and every 2 s after, so this is margin. One that never
    /// does: a bench image with a built-in replay flight built before #2095,
    /// which skips every report while its sim runs (bench 2026-12-19).
    static let flightComputerVersionGraceSeconds: TimeInterval = 15
    /// Firmware that does not say whether its image has confirmed itself:
    /// how long a new flight computer image runs before the next step. Its
    /// own rule is 10 s of flight loop with the link proven, so this is that
    /// plus margin for the link proof.
    static let flightComputerConfirmSeconds: TimeInterval = 20
    /// The same for the out computer, which confirms at its first telemetry
    /// to the phone: margin after that telemetry has been seen.
    static let outComputerConfirmSeconds: TimeInterval = 5
    /// Firmware that says: how long each new image gets to confirm itself
    /// before the run stops. About 1 s and 20 s are normal.
    static let outComputerConfirmLimitSeconds: TimeInterval = 30
    static let flightComputerConfirmLimitSeconds: TimeInterval = 60
    /// How long the out computer gets to send that first telemetry once it is
    /// back on the link.
    static let outComputerTelemetrySeconds: TimeInterval = 30
    /// How often a power-on is repeated while the rail still reads off: a
    /// dropped cmd 8 must not cost the whole start window (#159).
    static let powerOnRetrySeconds: TimeInterval = 10
    static let pollSeconds: TimeInterval = 0.05

    /// Test hook, as OTASession's: scales every wait here. The transfer's
    /// own waits follow `ota.timeScale`.
    var timeScale: Double = 1.0

    /// Called with the hardware id once a run has finished and the settings
    /// hold is lifted, so the settings syncer can send what it held back.
    var onFinished: ((String) -> Void)?

    private let linkLookup: () -> (any RocketUpdateLink)?
    private let store: RocketUpdateStore
    private var task: Task<Void, Never>?
    private var runUnit: String?

    var link: (any RocketUpdateLink)? { linkLookup() }

    var isRunning: Bool {
        switch phase {
        case .idle, .done, .failed: return false
        default: return true
        }
    }

    init(ota: OTASession, store: RocketUpdateStore,
         linkLookup: @escaping () -> (any RocketUpdateLink)?) {
        self.ota = ota
        self.store = store
        self.linkLookup = linkLookup
    }

    // MARK: - Control

    /// Start a run. `.full` flashes both computers and records the run first;
    /// `.finish` continues the run recorded for this rocket with the images
    /// kept from it, flashing only what is still owed.
    func start(oc: Data, fc: Data, target: RocketUpdateTarget, mode: RocketUpdatePlan.Mode) {
        task?.cancel()
        task = Task { [weak self] in
            await self?.run(oc: oc, fc: fc, target: target, mode: mode)
        }
    }

    /// Continue the run this phone recorded for the connected rocket.
    func finish() {
        guard let unit = link?.unitID, let rec = store.record(for: unit) else {
            phase = .failed("There is no unfinished update for this board on this phone.")
            return
        }
        guard let images = store.images(for: unit) else {
            phase = .failed("The images kept for this update are missing or damaged. "
                + "Choose the two files again.")
            return
        }
        start(oc: images.oc, fc: images.fc, target: rec.target, mode: .finish)
    }

    func cancel() {
        task?.cancel()
        task = nil
        if ota.state != .idle && !otaTerminal { ota.cancel() }
        if let unit = runUnit { store.setRunning(unit, false) }
        runUnit = nil
        phase = .failed("Cancelled. The board may now run a mix of old and new firmware: "
            + "finish the update before flying.")
    }

    func reset() {
        guard !isRunning else { return }
        phase = .idle
    }

    /// The user gave up on the run recorded for `unitID`: drop its record and
    /// images, which lifts the settings hold, and let the syncer send what it
    /// held back, as a finished run does.
    func discard(unitID: String) {
        guard !isRunning, !unitID.isEmpty else { return }
        store.clear(unitID: unitID)
        phase = .idle
        onFinished?(unitID)
    }

    // MARK: - Flow

    private func run(oc: Data, fc: Data, target: RocketUpdateTarget,
                     mode: RocketUpdatePlan.Mode) async {
        guard let first = link, first.isConnected else {
            phase = .failed("The board is not connected.")
            return
        }
        let unit = first.unitID
        guard !unit.isEmpty else {
            phase = .failed("The board has not reported its hardware ID yet. Try again in a moment.")
            return
        }
        let railWasOn = first.hasReceivedTelemetry && first.pwrPinOn
        let steps = RocketUpdatePlan.steps(target: target,
                                           runningOC: first.firmwareVersion,
                                           runningFC: first.fcFirmwareVersion,
                                           mode: mode)
        if mode == .full {
            guard store.begin(unitID: unit, target: target, oc: oc, fc: fc) else {
                phase = .failed("Could not save the update on this phone, so it was not started.")
                return
            }
        }
        runUnit = unit
        store.setRunning(unit, true)

        do {
            for (i, computer) in steps.enumerated() {
                if computer == .flightComputer { try await startFlightComputer() }
                phase = .flashing(computer, step: i + 1, of: steps.count)
                try await flash(computer == .outComputer ? oc : fc, computer)
                try await confirm(computer, version: target.version(of: computer))
            }
            // A downgrade ends on the out computer, whose restart turned the
            // flight computer off; its version is unknown until it runs again.
            try await startFlightComputer()
            try check(target)
        } catch is CancellationError {
            return   // cancel() has said what happened
        } catch let error as RunError {
            store.setRunning(unit, false)
            runUnit = nil
            phase = .failed(error.message)
            return
        } catch {
            store.setRunning(unit, false)
            runUnit = nil
            phase = .failed(error.localizedDescription)
            return
        }

        store.clear(unitID: unit)
        store.setRunning(unit, false)
        runUnit = nil
        // The rocket was left powered down: put it back. Only now, once the
        // flight computer has confirmed its image.
        if !railWasOn, let l = link, l.isConnected { l.sendPowerState(railOn: false) }
        phase = .done(target)
        onFinished?(unit)
    }

    struct RunError: Error { let message: String }

    private var otaTerminal: Bool {
        switch ota.state {
        case .verified, .rollbackDetected, .versionNotReported, .failed: return true
        default: return false
        }
    }

    /// One transfer, through the fleet's OTA session.
    private func flash(_ image: Data, _ computer: RocketComputer) async throws {
        ota.reset()
        ota.start(data: image, targetIsFC: computer == .flightComputer)
        // OTASession bounds every one of its own waits; this only follows it.
        while true {
            try Task.checkCancellation()
            switch ota.state {
            case .verified:
                return
            case .rollbackDetected(let version):
                throw wentBack(computer, to: version)
            case .versionNotReported:
                // The image went in whole, but a run has to check versions
                // to go on, and this one cannot.
                throw RunError(message: "The \(computer.name) took the new image and restarted "
                    + "but has not reported its version, so the update cannot be checked. "
                    + "Make sure the rocket is on, then tap Finish update.")
            case .failed(let reason, let detail):
                throw RunError(message: UpdateFailureText.inBoardUpdate(
                    computer: computer.name, UpdateFailure(reason, detail)))
            default:
                try await sleep(Self.pollSeconds)
            }
        }
    }

    private func wentBack(_ computer: RocketComputer, to version: String) -> RunError {
        RunError(message: "The \(computer.name) went back to \(version): it did not "
            + "keep the new image. The board now runs a mix of firmware; finish the update "
            + "or flash the previous pair before flying.")
    }

    /// Wait while a new image confirms itself, so the next step does not
    /// restart its computer first.
    private func confirm(_ computer: RocketComputer, version: String) async throws {
        phase = .confirming(computer)
        if computer == .outComputer {
            // It confirms at its first telemetry to the connected phone.
            try await waitFor(Self.outComputerTelemetrySeconds,
                              orFail: "The out computer came back but sent no telemetry.") {
                [weak self] in self?.link?.hasReceivedTelemetry == true
            }
        }
        let fallback = computer == .outComputer ? Self.outComputerConfirmSeconds
                                                : Self.flightComputerConfirmSeconds
        let limit = computer == .outComputer ? Self.outComputerConfirmLimitSeconds
                                             : Self.flightComputerConfirmLimitSeconds
        // The flight computer's "confirmed" counts only after a "not
        // confirmed" seen here: a same-build flash is verified before the
        // flight computer restarts, while the old image's "confirmed" may
        // still be the latest word. The out computer sets it to "not
        // confirmed" at ready_to_boot, and a new image starts that way, so
        // it is always seen. The out computer's restart brings a new link
        // with nothing carried over, so its first answer stands.
        var sawUnconfirmed = computer == .outComputer
        let start = Date()
        while true {
            try Task.checkCancellation()
            let l = link
            let flag = computer == .outComputer ? l?.ocImageConfirmed : l?.fcImageConfirmed
            let running = (computer == .outComputer ? l?.firmwareVersion : l?.fcFirmwareVersion) ?? ""
            if RocketUpdatePlan.isKnown(running), running != version {
                throw wentBack(computer, to: running)
            }
            if flag == false { sawUnconfirmed = true }
            if flag == true, sawUnconfirmed { return }
            let waited = Date().timeIntervalSince(start) / timeScale
            // Firmware that does not say: the fixed wait.
            if flag == nil, waited >= fallback { return }
            if waited >= limit {
                throw RunError(message: "The \(computer.name) runs the new firmware but did not "
                    + "confirm it within \(Int(limit)) s, so it goes back to its previous firmware "
                    + "when it restarts. Turn the rocket off and on, then tap Finish update to send "
                    + "it again. If this happens again, the new firmware does not work on this "
                    + "board: flash the previous pair.")
            }
            try await sleep(Self.pollSeconds)
        }
    }

    /// Power the flight computer on if it is off, and wait until it can take
    /// an image and has reported its version, or has taken updates for
    /// `flightComputerVersionGraceSeconds` without one.
    ///
    /// Bench 2026-12-19: a flight computer that ran an image that never
    /// reports held a whole-rocket run here for the full 90 s, and the run
    /// ended with "did not start … Check the battery", though the flight
    /// computer was up. A version is not needed to send an image (OTASession
    /// reads "unknown" as no answer), and check() still compares both
    /// versions at the end.
    private func startFlightComputer() async throws {
        if let l = link, l.flightComputerServesUpdates,
           RocketUpdatePlan.isKnown(l.fcFirmwareVersion) { return }
        phase = .startingFlightComputer
        let deadline = Date().addingTimeInterval(Self.flightComputerStartSeconds * timeScale)
        var lastPowerOn: Date?
        var servingSince: Date?
        while Date() < deadline {
            try Task.checkCancellation()
            if let l = link, l.isConnected {
                if l.flightComputerServesUpdates {
                    if RocketUpdatePlan.isKnown(l.fcFirmwareVersion) { return }
                    let since = servingSince ?? Date()
                    servingSince = since
                    if Date().timeIntervalSince(since)
                        >= Self.flightComputerVersionGraceSeconds * timeScale { return }
                } else {
                    servingSince = nil
                }
                let rail = l.hasReceivedTelemetry && l.pwrPinOn
                let due = lastPowerOn.map {
                    Date().timeIntervalSince($0) >= Self.powerOnRetrySeconds * timeScale
                } ?? true
                if !rail && due {
                    l.sendPowerState(railOn: true)
                    lastPowerOn = Date()
                }
            }
            try await sleep(Self.pollSeconds)
        }
        // Up and taking updates when the window closed, just not yet past the
        // grace: it started, so go on.
        if let l = link, l.isConnected, l.flightComputerServesUpdates { return }
        throw RunError(message: "The flight computer did not start within "
            + "\(Int(Self.flightComputerStartSeconds)) s. Check the battery and try "
            + "Finish update again.")
    }

    /// Both computers on the versions sent.
    private func check(_ target: RocketUpdateTarget) throws {
        guard let l = link, l.isConnected else {
            throw RunError(message: "The board disconnected before both versions could be read.")
        }
        guard l.firmwareVersion == target.ocVersion, l.fcFirmwareVersion == target.fcVersion else {
            throw RunError(message: "After the update the out computer reports "
                + "\(l.firmwareVersion.isEmpty ? "nothing" : l.firmwareVersion) and the flight "
                + "computer \(l.fcFirmwareVersion.isEmpty ? "nothing" : l.fcFirmwareVersion), "
                + "not the versions sent.")
        }
    }

    // MARK: - Waits

    private func sleep(_ seconds: TimeInterval) async throws {
        try await Task.sleep(nanoseconds: UInt64(seconds * timeScale * 1_000_000_000))
    }

    private func waitFor(_ seconds: TimeInterval,
                         orFail message: String,
                         _ predicate: @MainActor () -> Bool) async throws {
        let deadline = Date().addingTimeInterval(seconds * timeScale)
        while Date() < deadline {
            try Task.checkCancellation()
            if predicate() { return }
            try await sleep(Self.pollSeconds)
        }
        throw RunError(message: message)
    }
}
