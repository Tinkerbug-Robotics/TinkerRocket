import XCTest
@testable import TinkerRocketApp

/// What the dashboard says beside the radio bars (#2157, `T10-S3`, `T10-S6`,
/// `T10-S10`, `T05-S7`), against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/radio_lines.json; the Android suite runs
/// the same file, RadioLinesTest.kt).
@MainActor
final class RadioLinesTests: XCTestCase {

    private func cases(_ list: String, atLeast: Int) throws -> [[String: Any]] {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/radio_lines.json")
        let file = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
        let found = try XCTUnwrap(file[list] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(found.count, atLeast, "the file lost its cases")
        return found
    }

    func testPacketsOfAnotherNetwork() throws {
        for c in try cases("otherNetwork", atLeast: 13) {
            let got = RadioLines.otherNetwork(
                drops: c["drops"] as? Int, heard: c["heard"] as? Int, baseID: c["base"] as? Int,
                appID: try XCTUnwrap(c["app"] as? Int), trackingHealthy: try XCTUnwrap(c["tracking"] as? Bool),
                canPickChannel: try XCTUnwrap(c["channel"] as? Bool))
            let expect = c["expect"] as? [Any]
            XCTAssertEqual(got?.text, expect?[0] as? String, "\(c["name"]!)")
            XCTAssertEqual(got?.warn, expect?[1] as? Bool, "\(c["name"]!)")
        }
    }

    func testWhetherAnotherChannelCanBePicked() throws {
        for c in try cases("pickChannel", atLeast: 13) {
            XCTAssertEqual(
                RadioLines.canPickChannel(
                    hopDisabled: c["hopOff"] as? Bool, region: (c["region"] as? Int).map(UInt8.init),
                    bwKHz: (c["bw"] as? Double).map(Float.init), inFlight: try XCTUnwrap(c["flying"] as? Bool)),
                c["expect"] as? Bool, "\(c["name"]!)")
        }
    }

    func testWhetherAnotherNetworkIsOnTheChannel() throws {
        func channel(_ mhz: Any?) -> RadioLines.OthersOnChannel.Channel {
            .init(mhz: (mhz as? Double).map(Float.init), hopDisabled: true)
        }
        for c in try cases("onChannel", atLeast: 9) {
            var others = RadioLines.OthersOnChannel()
            let frames = try XCTUnwrap(c["frames"] as? [[Any]])
            for f in frames { others.report(f[1] as? Int, on: channel(f[2]), at: try XCTUnwrap(f[0] as? Double)) }
            XCTAssertEqual(others.isHeard(on: channel(c["on"] ?? frames.last?[2]), at: try XCTUnwrap(c["now"] as? Double)),
                           c["expect"] as? Bool, "\(c["name"]!)")
        }
    }

    func testTheBannerOfABaseStationThatHeardNoRocket() throws {
        for c in try cases("waiting", atLeast: 3) {
            let got = RadioLines.waiting(region: (c["region"] as? Int).map(UInt8.init))
            XCTAssertEqual([got.title, got.detail], c["expect"] as? [String], "\(c["name"]!)")
        }
    }

    func testARocketLostOnAChosenChannel() throws {
        for c in try cases("lost", atLeast: 15) {
            let got = RadioLines.lostOnChannel(
                ageSec: try XCTUnwrap(c["age"] as? Double), state: try XCTUnwrap(c["state"] as? String),
                othersAgeSec: try XCTUnwrap(c["others"] as? [Double]),
                othersInFlight: try XCTUnwrap(c["othersFlying"] as? Bool), hopDisabled: c["hopOff"] as? Bool,
                region: (c["region"] as? Int).map(UInt8.init), freqMHz: (c["mhz"] as? Double).map(Float.init),
                scanning: try XCTUnwrap(c["scanning"] as? Bool))
            XCTAssertEqual(got, c["expect"] as? String, "\(c["name"]!)")
        }
    }
}
