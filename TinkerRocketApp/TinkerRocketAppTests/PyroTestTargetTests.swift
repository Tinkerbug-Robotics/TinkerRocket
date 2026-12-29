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

    func testTheWords() throws {
        XCTAssertEqual([
            "button": PyroTestText.button, "title": PyroTestText.title, "standBack": PyroTestText.standBack,
            "tooLongAgo": PyroTestText.tooLongAgo, "toChange": PyroTestText.toChange,
            "heading": PyroRocket(name: "Big Blue", boardID: 1, channels: nil).target(1, .imperial).heading,
        ], try SharedCases.file("pyro_test.json")["texts"] as? [String: String])
    }
}
