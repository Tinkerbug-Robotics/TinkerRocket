import XCTest
@testable import TinkerRocketApp

/// What the flight chart marks, its time and its readings (#2157, T08-S13;
/// tests_cpp/fixtures/app_behavior/flight_timeline.json, which the Android
/// suite runs too, FlightTimelineTest.kt).
final class FlightTimelineTests: XCTestCase {

    private var file: [String: Any] = [:]

    override func setUpWithError() throws {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/flight_timeline.json")
        file = try XCTUnwrap(try JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
    }

    private func cases(_ key: String) throws -> [[String: Any]] {
        try XCTUnwrap(file[key] as? [[String: Any]])
    }

    private func parse(_ lines: [String]) throws -> FlightCSVData {
        let url = FileManager.default.temporaryDirectory.appendingPathComponent("timeline-\(UUID().uuidString).csv")
        defer { try? FileManager.default.removeItem(at: url) }
        try lines.joined(separator: "\n").write(to: url, atomically: true, encoding: .utf8)
        return try CSVParser.parse(url: url)
    }

    func testWhatIsMarkedAndWhereTimeStarts() throws {
        for c in try cases("timelines") {
            let name = try XCTUnwrap(c["name"] as? String)
            let timeline = FlightTimeline(data: try parse(try XCTUnwrap(c["csv"] as? [String])),
                                          burnoutTimeS: c["burnout_time_s"] as? Double)
            XCTAssertEqual(timeline.launchS, c["launch_s"] as? Double, name)
            XCTAssertEqual(timeline.axisTitle, c["axis"] as? String, name)
            let events = try XCTUnwrap(c["events"] as? [[Any]])
            XCTAssertEqual(timeline.events.map(\.label), events.map { $0[0] as? String }, name)
            for (event, expected) in zip(timeline.events, events) {
                XCTAssertEqual(event.timeS, try XCTUnwrap(expected[1] as? Double), accuracy: 1e-9, "\(name): \(event.label)")
            }
        }
    }

    func testTimesAndReadings() throws {
        for c in try cases("times") {
            let timeline = FlightTimeline(launchS: c["from_launch"] as? Bool == true ? 4 : nil)
            XCTAssertEqual(timeline.time(try XCTUnwrap(c["s"] as? Double), decimals: try XCTUnwrap(c["decimals"] as? Int)),
                           c["text"] as? String)
        }
        for c in try cases("readings") {
            let column = try XCTUnwrap(c["column"] as? String)
            XCTAssertEqual(ChartReading.name(column), c["name"] as? String)
            XCTAssertEqual(ChartReading.text(try XCTUnwrap(c["value"] as? Double), column: column), c["text"] as? String)
        }
        for c in try cases("nearest") {
            XCTAssertEqual(ChartReading.nearest(in: try XCTUnwrap(c["x"] as? [Double]), to: try XCTUnwrap(c["to"] as? Double)),
                           c["index"] as? Int, "\(c)")
        }
    }

    func testLabelsDontCoverEachOther() throws {
        for c in try cases("label_rows") {
            let spans = try XCTUnwrap(c["spans"] as? [[Double]]).map { (lower: $0[0], upper: $0[1]) }
            XCTAssertEqual(FlightTimeline.rows(of: spans, gap: try XCTUnwrap(c["gap"] as? Double)),
                           c["rows"] as? [Int], c["name"] as? String ?? "")
        }
    }
}
