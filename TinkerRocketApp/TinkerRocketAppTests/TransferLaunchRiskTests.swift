import XCTest
@testable import TinkerRocketApp

/// When the app says "do not launch" before a file transfer, and what it says
/// (#2157 E5), against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/transfer_launch_risk.json; the Android
/// suite runs the same file, TransferLaunchRiskTest.kt).
@MainActor
final class TransferLaunchRiskTests: XCTestCase {

    private struct File: Decodable {
        let warns: [Warns]
        let armNeedsConsent: [Arm]
        let texts: [Texts]
    }
    private struct Warns: Decodable {
        let name: String
        let baseStation, telemetry, railOn: Bool
        let state: String
        let hearsLaunch: Bool?
        let expect: Bool
    }
    private struct Arm: Decodable {
        struct Revisions: Decodable { let fcBoard, ocBoard, fcFirmware, ocFirmware: String? }
        let name: String
        let revisions: Revisions
        let expect: Bool
    }
    private struct Texts: Decodable {
        let armNeedsConsent: Bool
        let downloadTitle, download, delete, missedLaunch: String
    }

    private func file() throws -> File {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/transfer_launch_risk.json")
        return try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    }

    func testWhenItWarns() throws {
        let cases = try file().warns
        XCTAssertGreaterThanOrEqual(cases.count, 10, "the file lost its cases")
        for c in cases {
            XCTAssertEqual(TransferLaunchRisk.warns(baseStation: c.baseStation,
                                                    hasReceivedTelemetry: c.telemetry,
                                                    pwrPinOn: c.railOn, state: c.state,
                                                    hearsLaunch: c.hearsLaunch),
                           c.expect, c.name)
        }
    }

    func testWhichBoardsNeedTheOutComputerToFire() throws {
        let cases = try file().armNeedsConsent
        XCTAssertGreaterThanOrEqual(cases.count, 10, "the file lost its cases")
        for c in cases {
            let r = c.revisions
            XCTAssertEqual(TransferLaunchRisk.armNeedsConsent(fcBoard: r.fcBoard, ocBoard: r.ocBoard,
                                                              fcFirmware: r.fcFirmware, ocFirmware: r.ocFirmware),
                           c.expect, c.name)
        }
    }

    func testTheWords() throws {
        let cases = try file().texts
        XCTAssertEqual(cases.map(\.armNeedsConsent), [true, false])
        for c in cases {
            XCTAssertEqual(TransferLaunchRisk.downloadTitle, c.downloadTitle)
            XCTAssertEqual(TransferLaunchRisk.downloadText(armNeedsConsent: c.armNeedsConsent), c.download)
            XCTAssertEqual(TransferLaunchRisk.deleteText(armNeedsConsent: c.armNeedsConsent), c.delete)
            XCTAssertEqual(TransferLaunchRisk.missedLaunchText(armNeedsConsent: c.armNeedsConsent), c.missedLaunch)
        }
    }
}
