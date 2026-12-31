import XCTest
@testable import TinkerRocketApp

/// A whole-rocket update against a simulated rocket: two computers, the
/// flight computer's rail, the out computer's restart dropping the link and
/// the rail, and the flight computer's restart behind the relay. Every wait
/// runs the production windows at 1/200 speed, as OTASessionFlowTests does.
@MainActor
final class RocketUpdateSessionFlowTests: XCTestCase {

    // MARK: - The simulated rocket

    /// What the rocket is, across links. A link is one BLE connection to its
    /// out computer; the out computer's restart ends it, and a new one comes.
    @MainActor
    final class FakeRocket {
        var ocInstalled: String
        var fcInstalled: String
        var rail: Bool
        /// The flight computer is through setup_fc() and serving the relay.
        var fcRunning: Bool
        /// The out computer has the flight computer's version. False after its
        /// own restart until the flight computer reports in ("unknown").
        var fcKnown = true
        var link: Link?
        /// A flight computer image that will not keep (rolls back on restart).
        var fcRejectsImages = false
        /// The flight computer never comes up, whatever the rail does.
        var fcDead = false
        /// The flight computer's running image never reports its version: a
        /// bench image with a built-in replay flight built before #2095. The
        /// image it gets next does.
        var fcSilent = false

        /// Phase 3: the firmware says whether each image has confirmed
        /// itself. Off, neither says (older firmware) and the run waits fixed
        /// times.
        var reportsConfirmation = false
        var ocConfirmed = true
        var fcConfirmed = true
        /// How long a new image takes to confirm itself, in real time.
        var ocConfirmDelay: UInt64 = 5_000_000
        var fcConfirmDelay: UInt64 = 20_000_000
        var ocNeverConfirms = false
        var fcNeverConfirms = false
        /// "oc confirmed", "fc confirmed" and "finished", in the order they
        /// happened.
        var events: [String] = []

        var powerCommands: [Bool] = []
        /// Which computer each transfer went to, in order.
        var flashed: [RocketComputer] = []

        init(oc: String, fc: String, rail: Bool = true) {
            ocInstalled = oc
            fcInstalled = fc
            self.rail = rail
            fcRunning = rail
            link = Link(self)
        }

        func powerOn() {
            rail = true
            guard !fcDead else { return }
            Task { @MainActor in
                try? await Task.sleep(nanoseconds: 5_000_000)
                self.fcRunning = true
                self.fcKnown = true
            }
        }

        func powerOff() {
            rail = false
            fcRunning = false
        }

        /// The out computer restarts into `version`: the link drops, the
        /// rail with it, and a new link comes once it is back.
        func rebootOutComputer(into version: String) {
            link = nil
            Task { @MainActor in
                try? await Task.sleep(nanoseconds: 5_000_000)
                self.ocInstalled = version
                self.rail = false
                self.fcRunning = false
                self.fcKnown = false
                self.ocConfirmed = false   // booted PENDING_VERIFY
                self.link = Link(self)
                guard !self.ocNeverConfirms else { return }
                try? await Task.sleep(nanoseconds: self.ocConfirmDelay)
                self.ocConfirmed = true
                self.events.append("oc confirmed")
            }
        }

        /// The flight computer restarts behind the relay into `version`.
        func rebootFlightComputer(into version: String) {
            fcRunning = false
            Task { @MainActor in
                // The out computer's "fc_ok":0 for ready_to_boot reaches the
                // phone after the status does: until then the old image's
                // "confirmed" is the latest word.
                try? await Task.sleep(nanoseconds: 2_000_000)
                self.fcConfirmed = false
                try? await Task.sleep(nanoseconds: 3_000_000)
                if !self.fcRejectsImages {
                    self.fcInstalled = version
                    self.fcSilent = false
                }
                self.fcRunning = true
                guard !self.fcNeverConfirms else { return }
                try? await Task.sleep(nanoseconds: self.fcConfirmDelay)
                self.fcConfirmed = true
                self.events.append("fc confirmed")
            }
        }

        @MainActor
        final class Link: RocketUpdateLink {
            unowned let rocket: FakeRocket
            init(_ rocket: FakeRocket) { self.rocket = rocket }

            var isConnected = true
            var isBaseStation: Bool { false }
            var otaStatus: OTAStatusUpdate?
            var otaMaxChunkSize = 507
            var unitID: String { "u1" }
            var hasReceivedTelemetry: Bool { true }
            var firmwareVersion: String { rocket.ocInstalled }
            var fcFirmwareVersion: String {
                rocket.fcKnown && !rocket.fcSilent ? rocket.fcInstalled : "unknown"
            }
            var pwrPinOn: Bool { rocket.rail }
            var flightComputerServesUpdates: Bool { rocket.rail && rocket.fcRunning }
            var ocImageConfirmed: Bool? { rocket.reportsConfirmation ? rocket.ocConfirmed : nil }
            var fcImageConfirmed: Bool? {
                rocket.reportsConfirmation && rocket.fcKnown && !rocket.fcSilent
                    ? rocket.fcConfirmed : nil
            }

            private var toFC = false
            private var bytes = Data()

            func clearOtaStatus() { otaStatus = nil }
            func sendOtaBegin(targetIsFC: Bool, totalSize: UInt32, sha256: Data) {
                toFC = targetIsFC
                bytes = Data()
                otaStatus = OTAStatusUpdate(state: .ready, bytes: 0, err: nil, fw: nil)
            }
            func sendOtaChunk(offset: UInt32, data: Data, isLast: Bool) async throws {
                bytes.append(data)
            }
            func sendOtaFinish() {
                let version = EspImage.parse(bytes)?.version ?? ""
                otaStatus = OTAStatusUpdate(state: .readyToBoot, bytes: bytes.count,
                                            err: nil, fw: version)
                rocket.flashed.append(toFC ? .flightComputer : .outComputer)
                if toFC {
                    rocket.rebootFlightComputer(into: version)
                } else {
                    // After this run of the main actor, so the session reads
                    // ready_to_boot before the link goes.
                    Task { @MainActor in self.rocket.rebootOutComputer(into: version) }
                }
            }
            func sendOtaAbort() {}
            func sendPowerState(railOn: Bool) {
                rocket.powerCommands.append(railOn)
                if railOn { rocket.powerOn() } else { rocket.powerOff() }
            }
        }
    }

    // MARK: - Helpers

    private let oldOC = "aaaa1111-v10+20261201-0900"
    private let oldFC = "aaaa1111-v10+20261201-0901"
    private let newOC = "bbbb2222-v10+20261211-1000"
    private let newFC = "bbbb2222-v10+20261211-1001"

    private var newTarget: RocketUpdateTarget {
        RocketUpdateTarget(ocVersion: newOC, fcVersion: newFC)
    }

    /// An image EspImage.parse reads `version` from (see OTASessionFlowTests).
    private func espImage(_ version: String, _ n: Int = 1200) -> Data {
        var b = [UInt8]((0..<n).map { UInt8($0 % 251) })
        b[0] = 0xE9
        b[32] = 0x32; b[33] = 0x54; b[34] = 0xCD; b[35] = 0xAB
        let v = Array(version.utf8)
        for (i, c) in v.enumerated() { b[48 + i] = c }
        b[48 + v.count] = 0
        return Data(b)
    }

    private func make(_ rocket: FakeRocket,
                      store: RocketUpdateStore) -> RocketUpdateSession {
        let ota = OTASession(linkLookup: { rocket.link })
        ota.timeScale = 1.0 / 200.0
        let s = RocketUpdateSession(ota: ota, store: store, linkLookup: { rocket.link })
        s.timeScale = 1.0 / 200.0
        return s
    }

    private func waitUntil(_ what: String, timeout: TimeInterval = 5.0,
                           _ predicate: () -> Bool) async throws {
        let deadline = Date().addingTimeInterval(timeout)
        while Date() < deadline {
            if predicate() { return }
            try await Task.sleep(nanoseconds: 2_000_000)
        }
        XCTFail("timed out waiting for \(what)")
        struct TimedOut: Error {}
        throw TimedOut()
    }

    private func isTerminal(_ p: RocketUpdateSession.Phase) -> Bool {
        switch p {
        case .done, .failed: return true
        default: return false
        }
    }

    // MARK: - Runs

    func testUpgrade_outComputerFirst_thenPowersTheFlightComputerOn_andFinishes() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)
        var finished: [String] = []
        session.onFinished = { finished.append($0) }

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("held from the start") { store.holdsSettings(unitID: "u1",
                                                                       runningOC: oldOC,
                                                                       runningFC: oldFC) }
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.flashed, [.outComputer, .flightComputer])
        XCTAssertEqual(rocket.ocInstalled, newOC)
        XCTAssertEqual(rocket.fcInstalled, newFC)
        // The out computer's restart turned the rail off; the run turned it on.
        XCTAssertEqual(rocket.powerCommands.first, true)
        // It was on before, so it stays on.
        XCTAssertFalse(rocket.powerCommands.contains(false))
        XCTAssertNil(store.record(for: "u1"), "a finished run leaves no record")
        XCTAssertFalse(store.holdsSettings(unitID: "u1", runningOC: newOC, runningFC: newFC))
        XCTAssertEqual(finished, ["u1"])
    }

    func testDowngrade_flightComputerFirst_andReadsItBackAfterTheOutComputer() async throws {
        let rocket = FakeRocket(oc: newOC, fc: newFC)
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)
        let old = RocketUpdateTarget(ocVersion: oldOC, fcVersion: oldFC)

        session.start(oc: espImage(oldOC), fc: espImage(oldFC), target: old, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(old))
        XCTAssertEqual(rocket.flashed, [.flightComputer, .outComputer])
        // The out computer went last and its restart turned the flight
        // computer off: the run powered it on to read its version.
        XCTAssertEqual(rocket.powerCommands, [true])
        XCTAssertTrue(rocket.fcKnown)
    }

    func testRailOffAtTheStart_isPutBackOffAtTheEnd() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC, rail: false)
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.powerCommands.last, false)
        XCTAssertFalse(rocket.rail)
    }

    func testSameBuildAgain_flashesBothAndFinishes() async throws {
        let rocket = FakeRocket(oc: newOC, fc: newFC)
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.flashed, [.outComputer, .flightComputer])
    }

    // MARK: - Confirmation reported (Phase 3)

    func testConfirmationReported_waitsForEachImage_pastTheFixedWaits() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.reportsConfirmation = true
        // Longer than the fixed 20 s wait (100 ms here), inside the 60 s
        // limit (300 ms).
        rocket.fcConfirmDelay = 180_000_000
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)
        session.onFinished = { _ in rocket.events.append("finished") }

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.events, ["oc confirmed", "fc confirmed", "finished"])
    }

    func testSameBuildAgain_waitsForTheNewImage_notTheOldOnesConfirmation() async throws {
        // Verified before the flight computer restarts (#1337), while the
        // phone still holds the old image's "confirmed".
        let rocket = FakeRocket(oc: newOC, fc: newFC)
        rocket.reportsConfirmation = true
        rocket.fcConfirmDelay = 180_000_000
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)
        session.onFinished = { _ in rocket.events.append("finished") }

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.events, ["oc confirmed", "fc confirmed", "finished"])
    }

    func testFlightComputerNeverConfirms_failsAtItsLimit_andKeepsTheRun() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.reportsConfirmation = true
        rocket.fcNeverConfirms = true
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        guard case .failed(let reason) = session.phase else {
            return XCTFail("expected a failure, got \(session.phase)")
        }
        XCTAssertTrue(reason.contains("flight computer runs the new firmware but did not confirm "
                                      + "it within 60 s"), reason)
        XCTAssertEqual(rocket.flashed, [.outComputer, .flightComputer])
        XCTAssertNotNil(store.record(for: "u1"), "the run stays on record")
    }

    func testOutComputerNeverConfirms_stopsBeforeTheFlightComputer() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.reportsConfirmation = true
        rocket.ocNeverConfirms = true
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        guard case .failed(let reason) = session.phase else {
            return XCTFail("expected a failure, got \(session.phase)")
        }
        XCTAssertTrue(reason.contains("out computer runs the new firmware but did not confirm "
                                      + "it within 30 s"), reason)
        XCTAssertEqual(rocket.flashed, [.outComputer])
    }

    func testTheFlagsComeFromFcIdentity_andAbsentMeansDoesNotSay() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        func feed(_ json: String) { d.parseTelemetryData(json.data(using: .utf8)) }
        XCTAssertNil(d.ocImageConfirmed)
        feed(#"{"type":"fc_identity","fc_fw":"abc","fc_board":"V10","oc_board":"V10","fc_gnss":"","oc_ok":1,"fc_ok":0}"#)
        XCTAssertEqual(d.ocImageConfirmed, true)
        XCTAssertEqual(d.fcImageConfirmed, false)
        // An FC image that does not say, behind the same out computer.
        feed(#"{"type":"fc_identity","fc_fw":"abc","fc_board":"V10","oc_board":"V10","fc_gnss":"","oc_ok":1}"#)
        XCTAssertEqual(d.ocImageConfirmed, true)
        XCTAssertNil(d.fcImageConfirmed)
        // An out computer that predates both.
        feed(#"{"type":"fc_identity","fc_fw":"abc","fc_board":"V10","oc_board":"V10","fc_gnss":""}"#)
        XCTAssertNil(d.ocImageConfirmed)
        XCTAssertNil(d.fcImageConfirmed)
    }

    // MARK: - Failures

    func testFlightComputerRollsBack_failsAndKeepsHolding() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.fcRejectsImages = true
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        guard case .failed(let reason) = session.phase else {
            return XCTFail("expected a failure, got \(session.phase)")
        }
        XCTAssertTrue(reason.contains("went back to \(oldFC)"), reason)
        XCTAssertEqual(store.record(for: "u1")?.target, newTarget, "the run stays on record")
        XCTAssertFalse(store.running.contains("u1"))
        XCTAssertTrue(store.holdsSettings(unitID: "u1", runningOC: newOC, runningFC: oldFC),
                      "new out computer, old flight computer: still held")
    }

    func testFlightComputerNeverStarts_failsAfterItsStartWindow() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.fcDead = true
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        guard case .failed(let reason) = session.phase else {
            return XCTFail("expected a failure, got \(session.phase)")
        }
        XCTAssertTrue(reason.contains("did not start"), reason)
        XCTAssertEqual(rocket.flashed, [.outComputer])
        XCTAssertNotNil(store.record(for: "u1"))
    }

    /// Bench 2026-12-19: the flight computer ran an image that never reports
    /// its version. The out computer's step went fine, then the run waited the
    /// whole 90 s for a version and said "did not start … Check the battery".
    /// Up and taking updates is enough to send it the image.
    func testUpgrade_aFlightComputerThatNeverReports_stillGetsItsImage() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.fcSilent = true
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.flashed, [.outComputer, .flightComputer])
        XCTAssertEqual(rocket.fcInstalled, newFC)
        XCTAssertNil(store.record(for: "u1"))
    }

    func testCancel_stopsAndKeepsTheRunOnRecord() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.fcDead = true   // parks the run on "starting the flight computer"
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("waiting for the flight computer") {
            session.phase == .startingFlightComputer
        }
        session.cancel()

        guard case .failed(let reason) = session.phase else {
            return XCTFail("expected cancelled, got \(session.phase)")
        }
        XCTAssertTrue(reason.hasPrefix("Cancelled"), reason)
        XCTAssertFalse(store.running.contains("u1"))
        XCTAssertNotNil(store.record(for: "u1"))
        // It stays cancelled: nothing later overwrites it.
        try await Task.sleep(nanoseconds: 100_000_000)
        XCTAssertTrue({ if case .failed = session.phase { return true }; return false }())
    }

    func testNotConnected_saysSoAndRecordsNothing() async throws {
        let rocket = FakeRocket(oc: oldOC, fc: oldFC)
        rocket.link = nil
        let store = RocketUpdateStore(directory: nil)
        let session = make(rocket, store: store)

        session.start(oc: espImage(newOC), fc: espImage(newFC), target: newTarget, mode: .full)
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .failed("The board is not connected."))
        XCTAssertNil(store.record(for: "u1"))
    }

    // MARK: - Finishing

    func testFinish_afterTheOutComputerLanded_flashesOnlyTheFlightComputer() async throws {
        // A run that stopped after its first step: new out computer, old
        // flight computer, rail off after the out computer's restart.
        let rocket = FakeRocket(oc: newOC, fc: oldFC, rail: false)
        let store = RocketUpdateStore(directory: nil)
        store.begin(unitID: "u1", target: newTarget, oc: espImage(newOC), fc: espImage(newFC))
        let session = make(rocket, store: store)

        session.finish()
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.flashed, [.flightComputer])
        XCTAssertNil(store.record(for: "u1"))
    }

    /// The bench case itself: Finish update with the out computer done and the
    /// flight computer up on an image that never reports. It used to stall the
    /// same 90 s on every try.
    func testFinish_aFlightComputerThatNeverReports_getsItsImage() async throws {
        let rocket = FakeRocket(oc: newOC, fc: oldFC)
        rocket.fcSilent = true
        let store = RocketUpdateStore(directory: nil)
        store.begin(unitID: "u1", target: newTarget, oc: espImage(newOC), fc: espImage(newFC))
        let session = make(rocket, store: store)

        session.finish()
        try await waitUntil("the run ends") { isTerminal(session.phase) }

        XCTAssertEqual(session.phase, .done(newTarget))
        XCTAssertEqual(rocket.flashed, [.flightComputer])
        XCTAssertNil(store.record(for: "u1"))
        // No power-on: the rail was on and the flight computer up.
        XCTAssertEqual(rocket.powerCommands, [])
    }

    func testFinish_withNoRecord_saysSo() {
        let rocket = FakeRocket(oc: newOC, fc: oldFC)
        let session = make(rocket, store: RocketUpdateStore(directory: nil))
        session.finish()
        XCTAssertEqual(session.phase, .failed("There is no unfinished update for this board on this phone."))
    }

    func testDiscard_dropsTheRecord_liftsTheHold_andLetsTheSyncerSend() {
        let rocket = FakeRocket(oc: newOC, fc: oldFC)
        let store = RocketUpdateStore(directory: nil)
        store.begin(unitID: "u1", target: newTarget, oc: espImage(newOC), fc: espImage(newFC))
        let session = make(rocket, store: store)
        var finished: [String] = []
        session.onFinished = { finished.append($0) }
        XCTAssertTrue(store.holdsSettings(unitID: "u1", runningOC: newOC, runningFC: oldFC))

        session.discard(unitID: "u1")

        XCTAssertNil(store.record(for: "u1"))
        XCTAssertFalse(store.holdsSettings(unitID: "u1", runningOC: newOC, runningFC: oldFC))
        XCTAssertEqual(session.phase, .idle)
        XCTAssertEqual(finished, ["u1"])
        XCTAssertTrue(rocket.flashed.isEmpty, "nothing is flashed")
    }

    // MARK: - The store on disk

    func testStore_keepsARunAcrossARestartOfTheApp_andRefusesDamagedImages() throws {
        let dir = FileManager.default.temporaryDirectory
            .appendingPathComponent("RocketUpdateStoreTests-\(UUID().uuidString)")
        defer { try? FileManager.default.removeItem(at: dir) }

        let a = RocketUpdateStore(directory: dir)
        XCTAssertTrue(a.begin(unitID: "u1", target: newTarget,
                              oc: espImage(newOC), fc: espImage(newFC)))

        let b = RocketUpdateStore(directory: dir)
        XCTAssertEqual(b.record(for: "u1")?.target, newTarget)
        XCTAssertEqual(b.images(for: "u1")?.oc, espImage(newOC))
        XCTAssertTrue(b.holdsSettings(unitID: "u1", runningOC: newOC, runningFC: oldFC))

        try Data([0x00]).write(to: dir.appendingPathComponent("u1/fc.bin"))
        XCTAssertNil(b.images(for: "u1"), "a damaged image is never handed back")

        b.clear(unitID: "u1")
        XCTAssertNil(RocketUpdateStore(directory: dir).record(for: "u1"))
    }
}
