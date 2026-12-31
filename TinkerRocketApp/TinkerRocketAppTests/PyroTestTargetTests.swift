import XCTest
@testable import TinkerRocketApp

/// The test of a pyro channel and its page through a base station, against the
/// cases both apps share (tests_cpp/fixtures/app_behavior/pyro_test.json, whose
/// `_comment` is the format). Android twin: PyroTestTargetTest.kt.
final class PyroTestTargetTests: XCTestCase {

    private typealias Object = SharedCases.Object

    private func cases(_ key: String) throws -> [Object] {
        try XCTUnwrap(SharedCases.file("pyro_test.json")[key] as? [Object])
    }

    func testWhyATestCannotRunNow() throws {
        let cases = try cases("blocks")
        XCTAssertEqual(cases.count, 19, "the file lost its cases")
        for one in cases {
            func flag(_ key: String, _ standard: Bool) -> Bool { one[key] as? Bool ?? standard }
            let path: PyroPathBlock?
            switch one["path"] as? String {
            case "file": path = .sendingFile
            case "silent": path = .noTelemetry
            default: path = nil
            }
            let block = PyroTestBlock.of(
                connected: flag("connected", true), relayed: flag("relay", false), path: path, railOn: flag("power", true),
                follows: flag("follows", true), idShared: flag("shared", false), heard: flag("heard", true),
                firing: flag("firing", false), state: one["state"] as? String ?? "READY", simulated: flag("sim", false))
            XCTAssertEqual(block?.text, one["text"] as? String, "\(one)")
            if let noFire = one["noFire"] as? String { XCTAssertEqual(block?.noFireText, noFire, "\(one)") }
        }
    }

    func testWhatAChannelIsSetTo() throws {
        for one in try cases("settings") {
            let set = (one["set"] as? Object).map(SharedCases.channel), units = SharedCases.units(one["units"])
            XCTAssertEqual(PyroTestText.trigger(set, units), one["tile"] as? String, "\(one)")
            XCTAssertEqual(PyroTestText.setting(set, units), one["line"] as? String, "\(one)")
        }
        for one in try cases("rows") {
            let channel = SharedCases.channel(try XCTUnwrap(one["stored"] as? Object))
            XCTAssertEqual(PyroTestText.rows(channel, SharedCases.units(one["units"])).map { [$0.label, $0.value] },
                           one["rows"] as? [[String]], "\(one)")
        }
    }

    func testWhichBoardFires() throws {
        for one in try cases("boards") {
            func id(_ key: String) -> UInt8? { (one[key] as? NSNumber)?.uint8Value }
            XCTAssertEqual(PyroTestText.board(relayed: one["relay"] as? Bool ?? false, followed: id("followed"),
                                              own: try XCTUnwrap(id("own"))),
                           one["text"] as? String, "\(one)")
        }
    }

    private static let readings: [BLEDevice.PyroContinuity] = [.present, .open, .untested, .noData]

    func testWhetherTheRocketFired() throws {
        let cases = try cases("results")
        XCTAssertEqual(cases.count, 15, "the file lost its cases")
        for one in cases {
            func reading(_ key: String) -> BLEDevice.PyroContinuity {
                switch one[key] as? String {
                case "present": return .present
                case "open": return .open
                case "untested": return .untested
                default: return .noData
                }
            }
            let result = PyroDirectResult.of(was: try XCTUnwrap(one["was"] as? Bool), now: try XCTUnwrap(one["now"] as? Bool),
                                             before: reading("before"), after: reading("after"))
            XCTAssertEqual(result.text(1), one["text"] as? String, "\(one)")
            XCTAssertEqual(result == .fired, one["good"] as? Bool ?? false, "\(one)")
        }
    }

    /// Through a base station: by the rocket's own word where it sends one.
    func testARelayedResultGoesByTheRocketsWord() throws {
        let cases = try cases("relayed")
        XCTAssertEqual(cases.count, 9, "the file lost its cases")
        for one in cases {
            func reading(_ key: String) -> BLEDevice.PyroContinuity {
                switch one[key] as? String {
                case "present": return .present
                case "open": return .open
                default: return .noData
                }
            }
            let result = PyroDirectResult.relayed(
                channel: 1, was: try XCTUnwrap(one["was"] as? Bool),
                report: (one["pr"] as? Int).map(RadioPyroReport.init(bits:)),
                before: reading("before"), after: reading("after"))
            XCTAssertEqual(result?.text(1), one["text"] as? String, "\(one)")
            XCTAssertEqual(result == .fired, one["good"] as? Bool ?? false, "\(one)")
        }
    }

    func testABoardThatIsNotInMyDevicesIsNamedOnlyWhereItsIDIsKnown() throws {
        let cases = try cases("unknownBoard")
        XCTAssertEqual(cases.count, 5, "the file lost its cases")
        for one in cases {
            let said = PyroTestText.isUnknown(relayedID: one["id"] as? String, known: try XCTUnwrap(one["known"] as? Bool),
                                              shared: one["shared"] as? Bool ?? false)
            XCTAssertEqual(said, one["said"] as? Bool, "\(one)")
        }
    }

    /// Green takes a channel that went from CONT to OPEN, and the rocket's own word.
    func testEveryOtherResultSaysToTreatTheChargeAsLive() {
        for was in [false, true] {
            for now in [false, true] {
                for before in Self.readings {
                    for after in Self.readings {
                        let result = PyroDirectResult.of(was: was, now: now, before: before, after: after)
                        let good = now && before == .present && after == .open
                        XCTAssertEqual(result == .fired, good, "\(was) \(now) \(before) \(after)")
                        XCTAssertEqual(result.text(1).contains("as live"), !good, "\(was) \(now) \(before) \(after)")
                    }
                }
            }
        }
    }

    func testTheWords() throws {
        XCTAssertEqual([
            "button": PyroTestText.button, "title": PyroTestText.title, "standBack": PyroTestText.standBack,
            "tooLongAgo": PyroTestText.tooLongAgo, "toChange": PyroTestText.toChange,
            "covered": PyroTestText.covered, "unknownBoard": PyroTestText.unknownBoard,
            "heading": PyroRocket(name: "Big Blue", boardID: 1, channels: nil).target(1, .imperial).heading,
        ], try SharedCases.file("pyro_test.json")["texts"] as? [String: String])
    }
}
