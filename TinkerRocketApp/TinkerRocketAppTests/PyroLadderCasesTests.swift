import XCTest
@testable import TinkerRocketApp

/// The pyro card's state, lines, marks and footer, against the cases both apps
/// share (tests_cpp/fixtures/app_behavior/pyro_card.json, whose `_comment` is
/// the format). Android twin: PyroLadderCasesTest.kt.
@MainActor
final class PyroLadderCasesTests: XCTestCase {

    private typealias Object = [String: Any]

    private static let file: URL = {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/pyro_card.json")
    }()

    private func fixture() throws -> Object {
        try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: Self.file)) as? Object)
    }

    private func cases(_ file: Object) throws -> [Object] {
        let cases = try XCTUnwrap(file["cases"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 70, "the file lost its cases")
        return cases
    }

    private func ladder(_ one: Object, base: Object) throws -> PyroLadder {
        let now = Date(timeIntervalSince1970: 2_000_000)
        return PyroLadder.of(
            try telemetry(one, base: base), relayed: one["relayed"] as? Bool ?? false,
            freshness: try freshness(one["fresh"], now: now), now: now,
            powerOffSent: one["powerOffSent"] as? Bool ?? false, poweringOn: one["poweringOn"] as? Bool ?? false,
            linkDown: one["linkDown"] as? Bool ?? false)
    }

    func testTheSharedCases() throws {
        let file = try fixture()
        for one in try cases(file) {
            let name = try XCTUnwrap(one["name"] as? String)
            let got = try ladder(one, base: file)
            let state = try XCTUnwrap(one["state"] as? String, name)
            XCTAssertEqual(got.state.word, state, "\(name): state")
            XCTAssertEqual(got.title, "Pyro \(state)", "\(name): title")
            XCTAssertEqual(got.lines.map { [$0.text, $0.level.rawValue] }, one["lines"] as? [[String]], "\(name): lines")
            let marks = try XCTUnwrap(one["marks"] as? [Any], name).map { $0 as? String }
            XCTAssertEqual(got.marks.map { $0?.text }, marks, "\(name): marks")
            XCTAssertEqual(got.footer, one["footer"] as? String, "\(name): footer")
        }
    }

    /// A wrong SAFE is worse than no word: every way to it is in the file, and
    /// each is a live Bluetooth frame.
    func testSafeOnlyOfLiveBluetoothDataWithThePowerOff() throws {
        let file = try fixture()
        let all = try cases(file)
        let safe = try all.filter { try ladder($0, base: file).state == .safe }
        XCTAssertEqual(safe.map { $0["name"] as? String }, ["off by live Bluetooth data"])
        // And from no frame of the file once anything stands in the way.
        let notLive: [(String, Any)] = [
            ("relayed", true), ("poweringOn", true), ("linkDown", true), ("powerOffSent", true),
            ("fresh", ["stale": 4]), ("fresh", ["lost": 90]), ("fresh", "never"),
        ]
        for one in all {
            for (key, value) in notLive {
                var changed = one
                changed[key] = value
                XCTAssertNotEqual(try ladder(changed, base: file).state, .safe, "\(one["name"] ?? ""): \(key) \(value)")
            }
        }
    }

    /// Through a base station neither SAFE nor FIRING.  And without a word of
    /// the rocket's on its charges ("pr") no channel is said to have fired or
    /// not: that must never come of a missing report.
    func testWhatTheRadioCannotSay() throws {
        let file = try fixture()
        for one in try cases(file) {
            let name = one["name"] as? String ?? ""
            var relayed = one
            relayed["relayed"] = true
            for key in ["powerOffSent", "poweringOn", "linkDown"] { relayed[key] = nil }
            var frame = one["frame"] as? Object ?? [:]
            frame["pr"] = NSNull()
            relayed["frame"] = frame
            let got = try ladder(relayed, base: file)
            XCTAssertTrue([.armed, .locked, .notKnown].contains(got.state), name)
            XCTAssertTrue(got.marks.allSatisfy { $0 == nil || $0 == .notReported }, name)
            XCTAssertNotNil(got.footer, name)
            XCTAssertFalse(got.lines.contains { $0.text.contains("FIRED.") || $0.text.contains("not fired") }, name)
            // On its own link there is no footer.
            if one["relayed"] as? Bool != true { XCTAssertNil(try ladder(one, base: file).footer, name) }
        }
    }

    /// LOCKED never stands without the charge words (docs/glossary.md).
    func testLockedAlwaysWithTheChargeWords() throws {
        let file = try fixture()
        let locked = try cases(file).filter { try ladder($0, base: file).state == .locked }
        XCTAssertGreaterThanOrEqual(locked.count, 12, "the file lost its landed cases")
        for one in locked {
            XCTAssertGreaterThanOrEqual(try ladder(one, base: file).lines.count, 2, one["name"] as? String ?? "")
        }
    }

    func testTheWordsOfPowerOn() throws {
        let words = try XCTUnwrap(fixture()["powerOn"] as? [String: String])
        XCTAssertEqual(words, ["caption": PowerOnText.caption, "busyCaption": PowerOnText.busyCaption])
    }

    func testTheWordsBesideTheCard() throws {
        let file = try fixture()
        XCTAssertEqual(file["relayNotes"] as? [String: String],
                       ["unknown": PyroRocket.unknownNote, "owed": PyroRocket.owedNote])
        XCTAssertEqual(file["sharedSwitch"] as? String, PyroChannelText.sharedSwitch)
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

    private func freshness(_ fresh: Any?, now: Date) throws -> RocketFreshness {
        if let word = fresh as? String { return word == "never" ? .lost(lastSeen: nil) : .live }
        guard let fresh = fresh as? [String: NSNumber] else { return .live }
        if let age = fresh["paced"] { return .paced(age: age.doubleValue, every: try XCTUnwrap(fresh["every"]).doubleValue) }
        if let age = fresh["stale"] { return .stale(age: age.doubleValue) }
        return .lost(lastSeen: now.addingTimeInterval(-(try XCTUnwrap(fresh["lost"]).doubleValue)))
    }
}
