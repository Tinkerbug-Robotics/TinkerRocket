import XCTest
@testable import TinkerRocketApp

/// The starter checklist, the add menu, the words of a held step, the line on a
/// main set above the expected apogee, and when a calibration was made, against
/// the cases both apps share (tests_cpp/fixtures/app_behavior/checklist.json,
/// whose `_comment` is the format). Android twin: ChecklistCasesTest.kt.
@MainActor
final class ChecklistCasesTests: XCTestCase {

    private typealias Object = [String: Any]

    private func fixture() throws -> Object {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/checklist.json")
        return try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? Object)
    }

    private func cases(_ key: String, atLeast count: Int) throws -> [Object] {
        let cases = try XCTUnwrap(fixture()[key] as? [Object], key)
        XCTAssertGreaterThanOrEqual(cases.count, count, "the file lost its \(key) cases")
        return cases
    }

    private func step(_ pair: [String]) throws -> PreflightItem {
        let kind = try XCTUnwrap(PreflightItemKind(rawValue: pair[0]), pair[0])
        return PreflightItem(title: pair[1], kind: kind)
    }

    func testTheStarterSteps() throws {
        XCTAssertEqual(PreflightStarter.steps.map { [$0.kind.rawValue, $0.title] }, try fixture()["starter"] as? [[String]])
        // An auto step says what it checks, as one from the add menu does.
        for step in PreflightStarter.steps where step.kind.isAuto { XCTAssertEqual(step.detail, step.kind.defaultDetail) }
    }

    /// The Step Menu is every rocket's: a step it has already is used, not made again.
    func testTheStarterListUsesTheStepsThatAreThere() throws {
        for one in try cases("starterOver", atLeast: 3) {
            let name = try XCTUnwrap(one["name"] as? String)
            let folder = FileManager.default.temporaryDirectory.appendingPathComponent("starter-\(UUID().uuidString)")
            defer { try? FileManager.default.removeItem(at: folder) }
            let store = PreflightStore(directory: folder)
            store.migrateToStepMenu(rocketIds: [])
            for pair in try XCTUnwrap(one["menu"] as? [[String]], name) { store.addMasterItem(try step(pair)) }
            let list = ChecklistID(rocketId: UUID(), unitID: "BOARD1")

            store.useStarterList(for: list)
            XCTAssertEqual(store.effectiveItems(for: list).map(\.title), one["steps"] as? [String], name)
            XCTAssertEqual(store.master.items.map(\.title), one["menuAfter"] as? [String], name)

            // Only an empty list is filled, and a second board's steps are the same ones.
            let ids = store.effectiveItems(for: list).map(\.id)
            store.unassign(ids[1], from: list)
            store.useStarterList(for: list)
            XCTAssertEqual(store.effectiveItems(for: list).count, ids.count - 1, "\(name): not over a list with steps")
            let other = ChecklistID(rocketId: UUID(), unitID: "BOARD2")
            store.useStarterList(for: other)
            XCTAssertEqual(store.effectiveItems(for: other).map(\.id), ids, name)
            XCTAssertEqual(store.master.items.map(\.title), one["menuAfter"] as? [String], "\(name): nothing twice")
        }
    }

    func testWhatAnAddMenuOffers() throws {
        let want = try XCTUnwrap(fixture()["addable"] as? [String: [String]])
        let editions: [AppEdition] = [.store, .dev], families: [BoardFamily?] = [.beetle, .mantis, nil]
        for edition in editions {
            for family in families {
                let features = AppFeatures(edition: edition, board: family)
                XCTAssertEqual(PreflightItemKind.addable(for: features).map(\.rawValue),
                               want[features.camera ? "camera" : "noCamera"], "\(edition) \(String(describing: family))")
            }
        }
        XCTAssertFalse(AppFeatures(edition: .dev, board: .beetle).camera)
        XCTAssertTrue(AppFeatures(edition: .dev, board: .mantis).camera)
    }

    func testTheWordsOfAHeldStep() throws {
        for one in try cases("held", atLeast: 2) {
            let at = try XCTUnwrap(one["at"] as? String)
            XCTAssertEqual(PreflightChecklist.heldText(at: at, note: one["note"] as? String), one["text"] as? String)
        }
    }

    func testAMainAboveTheExpectedApogee() throws {
        for one in try cases("aboveApogee", atLeast: 10) {
            let name = try XCTUnwrap(one["name"] as? String)
            let units: UnitSystem = one["units"] as? String == "metric" ? .metric : .imperial
            let apogee = (one["apogeeFt"] as? NSNumber)?.doubleValue
            let channels = try XCTUnwrap(one["channels"] as? [Object], name).map { c -> PyroChannelConfig in
                (enabled: try XCTUnwrap(c["enabled"] as? Bool), mode: try XCTUnwrap(c["mode"] as? NSNumber).uint8Value,
                 value: try XCTUnwrap(c["value"] as? NSNumber).floatValue, maxTiltDeg: 0, maxTiltEverDeg: 0,
                 minHeightM: 0, minClimbMps: 0, untilOn: false, untilTiltDeg: 0, untilMaxDelayS: 0)
            }
            XCTAssertEqual(channels.map { AboveApogee.editorLine($0, apogeeFt: apogee, units: units) },
                           try XCTUnwrap(one["editor"] as? [Any], name).map { $0 as? String }, name)
            XCTAssertEqual(AboveApogee.checklistLine(channels, apogeeFt: apogee, units: units),
                           one["checklist"] as? String, name)
        }
        XCTAssertNil(AboveApogee.editorLine(nil, apogeeFt: 100, units: .imperial), "a height that is no number yet")
    }

    func testWhenACalibrationWasMade() throws {
        for one in try cases("magNote", atLeast: 3) {
            XCTAssertEqual(BoardCalibration.magNote(date: try XCTUnwrap(one["date"] as? String),
                                                    rocket: one["rocket"] as? String, current: one["current"] as? String),
                           one["text"] as? String)
        }
        let states: [String: PadCalStatus.CalState] = [
            "idle": .idle, "running": .running, "done": .done, "rejected": .rejected, "refused": .refused]
        for one in try cases("gyroNote", atLeast: 8) {
            let state = try (one["state"] as? String).map { try XCTUnwrap(states[$0]) }
            XCTAssertEqual(BoardCalibration.gyroNote(one["calibrated"] as? Bool, state), one["text"] as? String, "\(one)")
        }
    }

    func testWhyASimulationCannotStart() throws {
        for one in try cases("sim", atLeast: 2) {
            XCTAssertEqual(SimulationView.needsPad(steers: try XCTUnwrap(one["steers"] as? Bool)), one["text"] as? String)
        }
    }
}
