import XCTest
@testable import TinkerRocketApp

/// A pyro channel being edited, against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/pyro_channel.json, whose `_comment` is the
/// format). Android twin: PyroChannelDraftTest.kt.
final class PyroChannelDraftTests: XCTestCase {

    private typealias Object = SharedCases.Object

    private func fixture() throws -> Object { try SharedCases.file("pyro_channel.json") }

    func testTheSharedCases() throws {
        let cases = try XCTUnwrap(fixture()["cases"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 29, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            var draft = PyroChannelDraft(SharedCases.channel(try XCTUnwrap(one["stored"] as? Object)),
                                         isSet: one["isSet"] as? Bool ?? true, units: SharedCases.units(one["units"]))
            for step in try XCTUnwrap(one["do"] as? [[Any]]) {
                let what = try XCTUnwrap(step[0] as? String), text = step[1] as? String ?? ""
                switch what {
                case "enabled": draft.enabled = try XCTUnwrap(step[1] as? Bool)
                case "trigger": draft.pick(try XCTUnwrap(step[1] as? UInt8))
                case "value": draft.value = text
                case "tilt": draft.tilt = text
                case "tiltEver": draft.tiltEver = text
                case "minHeight": draft.minHeight = text
                case "minClimb": draft.minClimb = text
                case "until": draft.setUntil(try XCTUnwrap(step[1] as? Bool))
                case "untilMax": draft.untilMax = text
                case "units": draft.show(in: SharedCases.units(step[1]))
                default: XCTFail("\(name): \(what)?")
                }
            }
            XCTAssertEqual(draft.value, one["shows"] as? String, name)
            XCTAssertEqual(draft.hasChanges, one["changed"] as? Bool, name)
            let saves = one["saves"] as? Object
            XCTAssertEqual(draft.canSave, saves != nil, name)
            if let saves {
                let got = try XCTUnwrap(draft.channel, name), want = SharedCases.channel(saves)
                XCTAssertEqual(got.enabled, want.enabled, name)
                XCTAssertEqual(got.mode, want.mode, name)
                XCTAssertEqual(got.value, want.value, accuracy: 0.0001, name)
                XCTAssertEqual(got.maxTiltDeg, want.maxTiltDeg, name)
                XCTAssertEqual(got.maxTiltEverDeg, want.maxTiltEverDeg, name)
                XCTAssertEqual(got.minHeightM, want.minHeightM, accuracy: 0.0001, name)
                XCTAssertEqual(got.minClimbMps, want.minClimbMps, accuracy: 0.0001, name)
                XCTAssertEqual(got.untilOn, want.untilOn, name)
                XCTAssertEqual(got.untilTiltDeg, want.untilTiltDeg, name)
                XCTAssertEqual(got.untilMaxDelayS, want.untilMaxDelayS, accuracy: 0.0001, name)
            }
            if let line = one["line"] as? [Any] {
                XCTAssertEqual(draft.valueRange.text, line[0] as? String, name)
                XCTAssertEqual(draft.valueRange.accepted, line[1] as? Bool, name)
            }
        }
    }

    func testWhatTheFlightComputerHolds() throws {
        let cases = try XCTUnwrap(fixture()["held"] as? [Object])
        XCTAssertEqual(cases.count, 8)
        for one in cases {
            let held = PyroHeld(source: PyroConfigSource(rawValue: one["source"] as? String ?? "") ?? .unknown,
                                stored: one["stored"] as? Bool, poweredOn: try XCTUnwrap(one["on"] as? Bool),
                                enabled: try XCTUnwrap(one["enabled"] as? Bool),
                                trigger: PyroTriggerRule.triggerDescription(mode: 1, value: 91.44, unitSystem: .imperial))
            XCTAssertEqual(held.line, one["line"] as? String, "\(one)")
            XCTAssertEqual(PyroChannelText.leaveMessage(2, held: held), one["ask"] as? String, "\(one)")
        }
    }

    func testTheWords() throws {
        XCTAssertEqual([
            "title": PyroChannelText.title(2), "leaveTitle": PyroChannelText.leaveTitle(2),
            "discardTitle": PyroChannelText.discardTitle(2), "save": PyroChannelText.save,
            "discard": PyroChannelText.discard, "keepEditing": PyroChannelText.keepEditing, "test": PyroChannelText.test,
            "notHeard": PyroChannelText.leaveMessage(2, held: nil),
            "notConnected": PyroChannelText.notConnected("Beetle"), "otherRefused": PyroChannelText.otherRefused(2),
            "onBoard": PyroDelivery.onBoard.text, "sending": PyroDelivery.sending.text,
            "savedForOne": PyroDelivery.saved(for: ["Beetle"]), "savedForTwo": PyroDelivery.saved(for: ["Beetle", "Backup"]),
        ], try fixture()["texts"] as? [String: String])
    }
}

/// What the tests of the pyro channels read the shared files with.
enum SharedCases {
    typealias Object = [String: Any]

    static func file(_ name: String) throws -> Object {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/\(name)")
        return try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? Object)
    }

    /// What is not given is a new channel's.
    static func channel(_ o: Object) -> PyroChannelConfig {
        func number(_ key: String, _ standard: Float) -> Float { (o[key] as? NSNumber)?.floatValue ?? standard }
        return (enabled: o["enabled"] as? Bool ?? false, mode: UInt8(number("mode", 0)), value: number("value", 0),
                maxTiltDeg: UInt8(number("tilt", 20)), maxTiltEverDeg: UInt8(number("tiltEver", 60)),
                minHeightM: number("minHeight", 15), minClimbMps: number("minClimb", 15),
                untilOn: o["until"] as? Bool ?? false, untilTiltDeg: UInt8(number("untilTilt", 10)),
                untilMaxDelayS: number("untilMax", 10))
    }

    static func units(_ name: Any?) -> UnitSystem { name as? String == "metric" ? .metric : .imperial }
}
