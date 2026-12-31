import XCTest
@testable import TinkerRocketApp

/// The Attention list, a board whose two computers run different firmware,
/// and a simulated flight, against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/pad_warnings.json, whose `_comment` is
/// the format). Android twin: PadWarningCasesTest.kt.
@MainActor
final class PadWarningCasesTests: XCTestCase {

    private typealias Object = [String: Any]

    private static let file: URL = {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/pad_warnings.json")
    }()

    private func fixture() throws -> Object {
        try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: Self.file)) as? Object)
    }

    // MARK: - The Attention list

    func testTheSharedNotes() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["notes"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 27, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try telemetry(one, base: file)
            let relayed = one["relayed"] as? Bool ?? false
            let known = one["known"] as? Object ?? [:]
            let firmware = try (known["firmware"] as? String).map { try XCTUnwrap(BoardFirmware(rawValue: $0), name) }
            let verdict = PadVerdict.of(t, relayed: relayed, known: .init(firmware: firmware))
            XCTAssertEqual(verdict.headline, one["verdict"] as? String, name)

            let phase = DisplayPhase.of(t, relayed: relayed)
            let notes = PadNotes.of(t, relayed: relayed, phase: phase, verdict: verdict, known: .init(
                firmware: firmware,
                computersDiffer: known["computersDiffer"] as? Bool ?? false,
                loraOff: known["loraOff"] as? Bool ?? false,
                noRegion: known["noRegion"] as? Bool ?? false,
                lostOnChannel: known["lostOnChannel"] as? String,
                notCalibrated: known["notCalibrated"] as? String,
                trimmed: known["trimmed"] as? Bool ?? false,
                firmwareDiffers: known["firmwareDiffers"] as? String,
                pacing: known["pacing"] as? String))
            let got = notes.map { [$0.kind.rawValue, $0.level.rawValue, $0.text, $0.opensSettings] as NSArray }
            XCTAssertEqual(got as NSArray, one["notes"] as? NSArray, name)
            if PadNotes.isJudged(verdict, phase: phase) {
                XCTAssertFalse(notes.contains { $0.level == .stop }, "\(name): red beside a verdict that judges")
            }
        }
        let level = try XCTUnwrap(file["twoBoards"] as? String)
        XCTAssertEqual(PadNotes.twoBoards(["One", "Two"]).map { [$0.kind.rawValue, $0.level.rawValue, $0.text] },
                       [["twoBoards", level, "One"], ["twoBoards", level, "Two"]])
    }

    /// Whatever the board says on the pad, no line of the list is red beside
    /// a verdict that judges it, and so none stands red over "Ready to fly":
    /// what is red there is a reason of the verdict (#2157 T01-S4).
    func testNoLineIsRedWhileTheVerdictJudges() throws {
        let shifts = [0, 2, 4, 8, 10, 20, 12]   // baro, IMU, EKF, GNSS, battery, storage, pyro 1
        let extras: [[String: Any]] = [
            [:], ["pft": 1, "pfa": 33.0], ["slp": 1], ["vol": 6.8], ["vol": 12.4], ["vol": 6.8, "slp": 1],
            ["fs": 8208], ["btp": 2], ["btp": 1, "vol": 8.3], ["pft": 2, "slp": 1, "vol": 12.4, "hu": 3, "mst": 2, "pfo": 3],
        ]
        var judged = 0, ready = 0
        for state in ["READY", "PRELAUNCH"] {
            for n in 0..<(1 << (2 * shifts.count)) {
                var h = (1 << 6) | (1 << 14)   // magnetometer and pyro 2 OK
                for (i, shift) in shifts.enumerated() { h |= ((n >> (2 * i)) & 3) << shift }
                // Every extra with a sample of the words, all of them with the good word.
                for (e, extra) in extras.enumerated() where n % 61 == e || n == 0x1555 {
                    var frame: [String: Any] = ["st": state, "fs": 16, "vol": 7.9, "nsat": 14, "h": h]
                    frame.merge(extra) { _, own in own }
                    let t = try JSONDecoder().decode(TelemetryData.self, from: JSONSerialization.data(withJSONObject: frame))
                    for relayed in [false, true] {
                        for firmware in [nil, BoardFirmware.unfinished, .differs] {
                            let verdict = PadVerdict.of(t, relayed: relayed, known: .init(firmware: firmware))
                            let phase = DisplayPhase.of(t, relayed: relayed)
                            let notes = PadNotes.of(t, relayed: relayed, phase: phase, verdict: verdict, known: .init(
                                firmware: firmware, loraOff: true, lostOnChannel: "Lost", notCalibrated: "Not calibrated: gyro", trimmed: true,
                                firmwareDiffers: "Firmware differs", pacing: "Paced"))
                            guard PadNotes.isJudged(verdict, phase: phase) else { continue }
                            judged += 1
                            if verdict.level == .ok { ready += 1 }
                            if notes.contains(where: { $0.level == .stop }) {
                                return XCTFail("\(state) h=\(h) \(extra) relayed=\(relayed): \(verdict.headline) with"
                                               + " \(notes.filter { $0.level == .stop }.map(\.text))")
                            }
                        }
                    }
                }
            }
        }
        // The sweep met both: verdicts with reasons, and green ones.
        XCTAssertGreaterThan(judged, 1000)
        XCTAssertGreaterThan(ready, 0)
    }

    // MARK: - A board whose two computers do not match

    func testTheSharedFirmware() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["firmware"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 8, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let oc = try XCTUnwrap(one["oc"] as? String), fc = try XCTUnwrap(one["fc"] as? String)
            let got = BoardFirmware.of(held: one["held"] as? Bool ?? false, runningOC: oc, runningFC: fc)
            XCTAssertEqual(got?.rawValue, one["is"] as? String, name)
            XCTAssertEqual(BoardFirmware.computersDiffer(runningOC: oc, runningFC: fc), one["differ"] as? Bool ?? false, name)
        }
        let words = try XCTUnwrap(file["firmwareWords"] as? [String: [String]])
        XCTAssertEqual(words.count, 2)
        for (key, want) in words {
            let state = try XCTUnwrap(BoardFirmware(rawValue: key))
            XCTAssertEqual([state.short, state.why, state.fix], want, key)
            XCTAssertEqual(state.text, want[1] + " " + want[2], key)
        }
    }

    func testTheSharedPreflightStep() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["preflight"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 7, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let sync: ActiveRocketSyncer.SyncState = try XCTUnwrap(["synced": .synced, "idle": .idle][one["sync"] as? String ?? ""])
            let ctx = PreflightAutoContext(
                isConnected: one["connected"] as? Bool ?? false,
                isRelay: one["relayed"] as? Bool ?? false,
                syncState: sync,
                firmware: try (one["firmware"] as? String).map { try XCTUnwrap(BoardFirmware(rawValue: $0), name) },
                owedSettings: one["owed"] as? String)
            let want = try XCTUnwrap(one["status"] as? [String])
            let got: [String]
            switch try XCTUnwrap(PreflightChecklist.autoStatus(.settingsSynced, in: ctx), name) {
            case .satisfied:              got = ["satisfied"]
            case .pending(let text):      got = ["pending", text]
            case .waiting(let text):      got = ["waiting", text]
            case .notApplicable(let text): got = ["notApplicable", text]
            case .cannotCheck(let text):  got = ["cannotCheck", text]
            }
            XCTAssertEqual(Array(got.prefix(want.count)), want, name)
        }
    }

    // MARK: - A flight taken up again

    func testTheSharedRestoredFlight() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["restored"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 5, "the file lost its cases")
        for one in cases {
            let t = try telemetry(one, base: file)
            XCTAssertEqual(RestoredFlight.cardText(t, relayed: one["relayed"] as? Bool ?? false), one["card"] as? String,
                           "\(one["name"] ?? "")")
        }
        XCTAssertEqual(["button": RestoredFlight.button, "askTitle": RestoredFlight.askTitle,
                        "askText": RestoredFlight.askText, "confirm": RestoredFlight.confirm],
                       file["restoredWords"] as? [String: String])
        let answers = try XCTUnwrap(file["restoredAnswers"] as? [[Any]])
        XCTAssertGreaterThanOrEqual(answers.count, 8, "the file lost its answers")
        for one in answers {
            let answer: RestoredFlight.Answer
            switch one[0] as? String {
            case "asked": answer = .asked
            case "silent": answer = .silent
            default: answer = .board(UInt8(try XCTUnwrap(one[0] as? Int)))
            }
            let line = RestoredFlight.line(answer)
            XCTAssertEqual(line?.text, one[1] as? String, "\(one)")
            if let line { XCTAssertEqual(line.level.rawValue, one[2] as? String, "\(one)") }
            XCTAssertEqual(answer.isOpen, line?.level == .neutral, "\(one)")
        }
    }

    /// The button asks once, the board's answers follow, and silence is said.
    func testTheAnswerToTheEndOfARestoredFlight() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        var sent: [UInt8] = []
        d.commandTap = { command, _ in sent.append(command) }
        d.endRestoredFlight()
        XCTAssertEqual(sent, [69])
        XCTAssertEqual(d.restoredFlightAnswer, .asked)
        d.handleFileOpsFrame(Data([0xCF, 69, 0]))
        XCTAssertEqual(d.restoredFlightAnswer, .board(0))
        d.handleFileOpsFrame(Data([0xCF, 69, 4]))
        d.restoredFlightWaitIsOver(ask: d.restoredFlightAsks)
        XCTAssertEqual(d.restoredFlightAnswer, .board(4), "answered: the wait changes nothing")
        d.endRestoredFlight()
        d.restoredFlightWaitIsOver(ask: d.restoredFlightAsks - 1)
        XCTAssertEqual(d.restoredFlightAnswer, .asked, "the wait of the order before")
        d.restoredFlightWaitIsOver(ask: d.restoredFlightAsks)
        XCTAssertEqual(d.restoredFlightAnswer, .silent)
        d.handleFileOpsFrame(Data([0xCF, 69]))
        XCTAssertEqual(d.restoredFlightAnswer, .silent, "a cut frame")
        d.handleFileOpsFrame(Data([0xCF, 69, 3]))
        XCTAssertNil(d.restoredFlightAnswer)
    }

    // MARK: - A simulated flight

    func testTheSharedSimBanner() throws {
        let file = try fixture()
        let cases = try XCTUnwrap(file["sim"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 9, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try telemetry(one, base: file)
            let relayed = one["relayed"] as? Bool ?? false
            let phase = DisplayPhase.of(t, relayed: relayed)
            let shown = SimBanner.isShown(phase: phase, started: one["started"] as? Bool ?? false, t)
            XCTAssertEqual(shown, one["shown"] as? Bool, "\(name): shown")
            XCTAssertEqual(SimBanner.isFinished(t), one["finished"] as? Bool, "\(name): finished")
            XCTAssertEqual(SimBanner.isTagged(t, phase: phase), one["tagged"] as? Bool, "\(name): tagged")
            XCTAssertEqual(PinnedRow.of(t, relayed: relayed, freshness: .live).sim, one["tagged"] as? Bool, "\(name): row")
            if shown {
                let finished = SimBanner.isFinished(t)
                XCTAssertEqual([SimBanner.title(finished: finished), SimBanner.detail(finished: finished)],
                               one["banner"] as? [String], name)
            }
        }
        XCTAssertEqual(["tag": SimBanner.tag, "tagSpoken": SimBanner.tagSpoken, "stop": SimBanner.stop,
                        "stopSpoken": SimBanner.stopSpoken, "beforeStart": SimBanner.beforeStart],
                       file["simWords"] as? [String: String])
        // A row that is not tagged is as it was, and a row with no frame is not.
        XCTAssertFalse(PinnedRow.of(TelemetryData(), relayed: true, freshness: .lost(lastSeen: nil)).sim)
    }

    // MARK: - Reading a case (as PinnedRowCasesTests does)

    private func telemetry(_ one: Object, base: Object) throws -> TelemetryData {
        var frame = try XCTUnwrap(base["frame"] as? Object)
        for (key, value) in one["frame"] as? Object ?? [:] {
            frame[key] = value is NSNull ? nil : value
        }
        if one["health"] as? String != "none" {
            let health = try XCTUnwrap(base["health"] as? Object)
                .merging(one["health"] as? Object ?? [:]) { _, own in own }
            frame["h"] = try word(health)
        }
        return try JSONDecoder().decode(TelemetryData.self, from: JSONSerialization.data(withJSONObject: frame))
    }

    /// RocketComputerTypes.h, SH_*_SHIFT.
    private func word(_ health: Object) throws -> Int {
        let code = ["na": 0, "ok": 1, "degraded": 2, "bad": 3]
        var h = 0
        for (key, shift) in ["baro": 0, "imu": 2, "ekf": 4, "mag": 6, "gnss": 8, "batt": 10, "storage": 20, "absent": 22] {
            h |= try XCTUnwrap(code[try XCTUnwrap(health[key] as? String, key)]) << shift
        }
        for (key, shift) in ["pyro": 12, "measured": 24] {
            for (i, state) in try XCTUnwrap(health[key] as? [String]).enumerated() {
                h |= try XCTUnwrap(code[state]) << (shift + i * 2)
            }
        }
        return h
    }
}
