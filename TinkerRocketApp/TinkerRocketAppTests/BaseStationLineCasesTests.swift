import XCTest
@testable import TinkerRocketApp

/// What the base station's line says of the base station, against the cases both
/// apps share (tests_cpp/fixtures/app_behavior/base_station_line.json, whose
/// `_comment` is the format). Android twin: BaseStationLineCasesTest.kt.
@MainActor
final class BaseStationLineCasesTests: XCTestCase {

    private typealias Object = SharedCases.Object

    func testTheBatteryWatch() throws {
        let file = try SharedCases.file("base_station_line.json")
        XCTAssertEqual(file["limits"] as? [String: Int], ["low": BaseBatteryWatch.lowAt,
                                                          "nearlyEmpty": BaseBatteryWatch.nearlyEmptyAt,
                                                          "clears": BaseBatteryWatch.clearsAt])
        let cases = try XCTUnwrap(file["watch"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 9, "the file lost its cases")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            var watch = BaseBatteryWatch()
            var levels: [String] = [], colors: [String] = []
            for frame in try XCTUnwrap(one["frames"] as? [[Any]], name) {
                watch.note(soc: (frame[0] as? NSNumber)?.floatValue, currentMa: (frame[1] as? NSNumber)?.floatValue,
                           trimmed: frame.count > 2)
                levels.append(watch.level.rawValue)
                colors.append(watch.color.rawValue)
            }
            XCTAssertEqual(levels, one["level"] as? [String], name)
            XCTAssertEqual(colors, one["color"] as? [String], name)
        }
    }

    func testTheLine() throws {
        let cases = try XCTUnwrap(SharedCases.file("base_station_line.json")["lines"] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, 9, "the file lost its lines")
        for one in cases {
            let name = try XCTUnwrap(one["name"] as? String)
            var watch = BaseBatteryWatch()
            for _ in 0..<2 { watch.note(soc: (one["battery"] as? NSNumber)?.floatValue, currentMa: -90) }
            let line = BaseStationLine.of(watch, logs: one["logs"] as? Bool ?? false, closesInSec: one["closesInSec"] as? Int,
                                          storage: storage(one["storage"] as? String))
            XCTAssertEqual([line.battery, line.log].map { [$0.text, $0.level.rawValue] }, one["says"] as? [[String]], name)
            XCTAssertEqual(line.notes.map { [$0.level.rawValue, $0.text] }, one["notes"] as? [[String]], name)
        }
    }

    private func storage(_ said: String?) -> BaseStationStorageStats? {
        said.map {
            BaseStationStorageStats(totalBytes: $0 == "notMounted" ? 0 : 512_000_000, usedBytes: 0, freeBytes: 0,
                                    backend: $0 == "ok" ? 2 : 0, mounted: $0 != "notMounted", fallback: $0 == "fallback")
        }
    }
}
