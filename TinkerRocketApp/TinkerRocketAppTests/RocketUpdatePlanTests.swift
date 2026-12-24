import XCTest
@testable import TinkerRocketApp

/// The rules of a whole-rocket update, run against the case table the Android
/// suite runs too (RocketUpdatePlanTest.kt), plus the few iOS-only edges.
final class RocketUpdatePlanTests: XCTestCase {

    /// tests_cpp/fixtures/app_behavior/rocket_update.json, located as
    /// SettingsAccessTests finds its fixture.
    private static let fixtureURL: URL = {
        var url = URL(fileURLWithPath: #filePath)
        url.deleteLastPathComponent()   // RocketUpdatePlanTests.swift
        url.deleteLastPathComponent()   // TinkerRocketAppTests
        url.deleteLastPathComponent()   // TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/rocket_update.json")
    }()

    private func fixture() throws -> [String: Any] {
        let data = try Data(contentsOf: Self.fixtureURL)
        return try XCTUnwrap(try JSONSerialization.jsonObject(with: data) as? [String: Any])
    }

    private func target(_ any: Any?) -> RocketUpdateTarget? {
        guard let o = any as? [String: Any],
              let oc = o["oc"] as? String, let fc = o["fc"] as? String else { return nil }
        return RocketUpdateTarget(ocVersion: oc, fcVersion: fc)
    }

    // MARK: - The shared table

    func testSteps_matchTheSharedFixture() throws {
        let cases = try XCTUnwrap(try fixture()["steps"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 10, "the fixture lost its cases")
        for c in cases {
            let name = try XCTUnwrap(c["name"] as? String)
            let mode = try XCTUnwrap(RocketUpdatePlan.Mode(rawValue: try XCTUnwrap(c["mode"] as? String)))
            let got = RocketUpdatePlan.steps(target: try XCTUnwrap(target(c["target"])),
                                             runningOC: try XCTUnwrap(c["oc"] as? String),
                                             runningFC: try XCTUnwrap(c["fc"] as? String),
                                             mode: mode)
            XCTAssertEqual(got.map(\.rawValue), try XCTUnwrap(c["expect"] as? [String]), name)
        }
    }

    func testHold_matchesTheSharedFixture() throws {
        let cases = try XCTUnwrap(try fixture()["hold"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 5, "the fixture lost its cases")
        for c in cases {
            let name = try XCTUnwrap(c["name"] as? String)
            let got = RocketUpdatePlan.holdsSettings(pending: target(c["pending"]),
                                                     runActive: try XCTUnwrap(c["runActive"] as? Bool),
                                                     runningOC: try XCTUnwrap(c["oc"] as? String),
                                                     runningFC: try XCTUnwrap(c["fc"] as? String))
            XCTAssertEqual(got, try XCTUnwrap(c["expect"] as? Bool), name)
        }
    }

    func testStart_matchesTheSharedFixture() throws {
        let cases = try XCTUnwrap(try fixture()["start"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 10, "the fixture lost its cases")
        for c in cases {
            let name = try XCTUnwrap(c["name"] as? String)
            let got = RocketUpdatePlan.startRefusal(
                isConnected: try XCTUnwrap(c["connected"] as? Bool),
                isBaseStation: try XCTUnwrap(c["baseStation"] as? Bool),
                hasTelemetry: try XCTUnwrap(c["telemetry"] as? Bool),
                state: try XCTUnwrap(c["state"] as? String),
                pyroArmed: try XCTUnwrap(c["pyroArmed"] as? Bool),
                soc: (c["soc"] as? NSNumber)?.floatValue)
            XCTAssertEqual(got?.rawValue ?? "ok", try XCTUnwrap(c["expect"] as? String), name)
        }
    }

    func testPair_matchesTheSharedFixture() throws {
        let cases = try XCTUnwrap(try fixture()["pair"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 8, "the fixture lost its cases")
        for c in cases {
            let name = try XCTUnwrap(c["name"] as? String)
            let images = try XCTUnwrap(c["images"] as? [[String: Any]])
            let got = RocketUpdatePlan.pair(projects: images.map { $0["project"] as? String },
                                            versions: images.map { $0["version"] as? String })
            let expect = try XCTUnwrap(c["expect"] as? String)
            switch got {
            case .pair(let oc, let fc):
                XCTAssertEqual("ok", expect, name)
                XCTAssertEqual(oc, c["oc"] as? Int, name)
                XCTAssertEqual(fc, c["fc"] as? Int, name)
            case .refuse(let why):
                XCTAssertEqual(why.rawValue, expect, name)
            }
        }
    }

    // MARK: - Stamps

    func testCommit_isTheShaBeforeTheFirstDashOrPlus() {
        XCTAssertEqual(RocketUpdatePlan.commit(of: "eb631a18-v10+20261209-1141"), "eb631a18")
        XCTAssertEqual(RocketUpdatePlan.commit(of: "eb631a18-dirty-v10+20261209-1141"), "eb631a18")
        XCTAssertEqual(RocketUpdatePlan.commit(of: "abc1234+20260601-1430"), "abc1234")
        XCTAssertNil(RocketUpdatePlan.commit(of: ""))
        XCTAssertNil(RocketUpdatePlan.commit(of: "unknown"))
    }

    @MainActor
    func testCommit_agreesWithTheDashboardsMismatchRule() {
        for v in ["eb631a18-v10+20261209-1141", "ee4fe786-dirty-v9-bench+20261019-1830",
                  "abc1234+20260601-1430", "", "unknown", "  UNKNOWN "] {
            XCTAssertEqual(RocketUpdatePlan.commit(of: v), FirmwareStamp.gitSha(of: v), v)
        }
    }

    func testBuildStamp_sortsAsTime() {
        XCTAssertEqual(RocketUpdatePlan.buildStamp(of: "eb631a18-v10+20261209-1141"), "202612091141")
        XCTAssertNil(RocketUpdatePlan.buildStamp(of: "eb631a18-dirty-v10"))
        XCTAssertNil(RocketUpdatePlan.buildStamp(of: "eb631a18+2026"))
        XCTAssertLessThan(RocketUpdatePlan.buildStamp(of: "a+20261209-2359")!,
                          RocketUpdatePlan.buildStamp(of: "b+20261210-0000")!)
    }

    /// It is the board that is connected and updated, not the rocket.
    func testNotConnectedMessage() {
        XCTAssertEqual(RocketUpdateRefusal.notConnected.message(soc: nil), "Connect to the board first.")
    }

    func testNoTelemetryMessage() {
        XCTAssertEqual(RocketUpdateRefusal.noTelemetry.message(soc: nil), "Waiting for the board's first telemetry.")
    }

    func testLowBatteryMessage_namesTheChargeAndTheThreshold() {
        XCTAssertEqual(RocketUpdateRefusal.lowBattery.message(soc: 21.6),
                       "The battery is at 22 %. Charge it above 30 % first.")
    }
}
