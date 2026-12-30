import XCTest
@testable import TinkerRocketApp

/// The card at the top of the Region page (#2157 `GAP-U22`), against the cases
/// both apps share (tests_cpp/fixtures/app_behavior/region_status.json; the
/// Android suite runs the same file, RegionStatusTest.kt).
@MainActor
final class RegionStatusTests: XCTestCase {

    func testTheSharedCases() throws {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/region_status.json")
        let file = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
        let cases = try XCTUnwrap(file["cases"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 25, "the file lost its cases")
        func board(_ value: Any?) throws -> RegionStatus.Board? {
            guard let b = value as? [String: Any] else { return nil }
            return .init(region: UInt8(try XCTUnwrap(b["region"] as? Int)), held: b["held"] as? Int,
                         isOutside: b["outside"] as? Bool ?? false, isSwitchedOff: b["off"] as? Bool ?? false)
        }
        for c in cases {
            let name = try XCTUnwrap(c["name"] as? String)
            let got = RegionStatus.of(station: try board(c["station"]), rocket: try board(c["rocket"]),
                                      heard: (c["heard"] as? Int).map(UInt8.init))
            let want = (c["expect"] as? [Any]).map {
                RegionStatus(title: $0[1] as! String, detail: $0[2] as! String, warns: $0[0] as! Bool)
            }
            XCTAssertEqual(got, want, name)
        }
    }

    /// What of a board's readback counts; a base station has no fix of its own
    /// and no LoRa Telemetry switch.
    func testWhatABoardReports() {
        XCTAssertNil(RegionStatus.Board(nil, isRocket: true))
        XCTAssertNil(RegionStatus.Board(RocketConfig(), isRocket: true), "firmware from before regions")
        var cfg = RocketConfig()
        cfg.loraRegion = 0
        cfg.loraRegionFix = 0
        cfg.loraTxDisabled = true
        cfg.loraRegionHeld = 2
        XCTAssertEqual(RegionStatus.Board(cfg, isRocket: true),
                       .init(region: 0, held: 2, isOutside: true, isSwitchedOff: true))
        XCTAssertEqual(RegionStatus.Board(cfg, isRocket: false), .init(region: 0, held: 2))
    }
}
