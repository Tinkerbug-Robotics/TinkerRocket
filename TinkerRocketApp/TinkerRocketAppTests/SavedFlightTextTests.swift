import XCTest
@testable import TinkerRocketApp

/// What the app says about a saved flight, from its summary file to the words
/// (#2157, T08-S6, S8, S9, S11, S12), against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/saved_flight_text.json; the Android suite
/// runs the same file, SavedFlightTextTest.kt).
final class SavedFlightTextTests: XCTestCase {

    private func file() throws -> [String: Any] {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        url.appendPathComponent("tests_cpp/fixtures/app_behavior/saved_flight_text.json")
        return try XCTUnwrap(try JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
    }

    private let systems: [(String, UnitSystem)] = [("imperial", .imperial), ("metric", .metric)]

    func testTheFlightPage() throws {
        let flights = try XCTUnwrap(try file()["flights"] as? [[String: Any]])
        XCTAssertGreaterThan(flights.count, 3)
        for flight in flights {
            let name = try XCTUnwrap(flight["name"] as? String)
            let figures = FlightFigures(json: try XCTUnwrap(flight["summary"] as? [String: Any]))
            XCTAssertEqual(figures.landing.map { SavedFlightText.landing($0, byRadio: false) }, flight["landing"] as? String, name)
            for (key, system) in systems {
                let want = try XCTUnwrap(flight[key] as? [String: Any])
                XCTAssertEqual(SavedFlightText.rows(figures, system: system).map { [$0.label, $0.value] },
                               want["rows"] as? [[String]], "\(name), \(key)")
                XCTAssertEqual(SavedFlightText.headline(figures, system: system), want["headline"] as? String, "\(name), \(key)")
                let pyro = try XCTUnwrap(want["pyro"] as? [[Any]]).map {
                    SavedFlightText.PyroLine(setting: $0[0] as? String ?? "", outcome: $0[1] as? String, isWarning: $0[2] as? Bool ?? false)
                }
                XCTAssertEqual(SavedFlightText.pyro(figures, system: system), pyro, "\(name), \(key)")
            }
        }
    }

    func testTheRest() throws {
        let file = try file()
        for c in try XCTUnwrap(file["heardLive"] as? [[String: Any]]) {
            for (key, system) in systems {
                XCTAssertEqual(SavedFlightText.heardLive(maxAltitudeM: c["altitude"] as? Double, maxSpeedMps: c["speed"] as? Double,
                                                         system: system), c[key] as? String)
            }
        }
        for c in try XCTUnwrap(file["durations"] as? [[Any]]) {
            XCTAssertEqual(SavedFlightText.duration(try XCTUnwrap(c[0] as? Double)), c[1] as? String)
        }
        for c in try XCTUnwrap(file["radio"] as? [[String: Any]]) {
            let flights = try XCTUnwrap(c["rockets"] as? [Int]).map { id in
                var f = FlightFigures()
                f.rocketID = id
                return f
            }
            XCTAssertEqual(flights.indices.map { SavedFlightText.radioTitle($0, of: flights) }, c["titles"] as? [String])
        }
        XCTAssertEqual(SavedFlightText.radioNote, file["radioNote"] as? String)
        let landing = try XCTUnwrap(file["radioLanding"] as? [String: String])
        for (key, landed) in [("landed", true), ("heard", false)] {
            XCTAssertEqual(SavedFlightText.landing(FlightLanding(lat: 1, lon: 1, landed: landed), byRadio: true), landing[key])
        }
    }

    /// The path screen agrees with the flight's page, and says what its own
    /// figure is where the flight has none (T08-S9).
    func testThePathScreensFigures() {
        func point(_ m: Double, _ s: Double) -> TrackPoint { TrackPoint(lat: 40, lon: -74, altAglFt: mToFt(m), timeS: s) }
        let track = [point(5, 0), point(1238.6, 14), point(5, 120)]
        var figures = FlightFigures()
        var stats = TrajectoryStats(figures: figures, track: track)
        XCTAssertEqual(stats.maxAltitudeM, 1233.6, accuracy: 1e-6)
        XCTAssertEqual(stats.timeS, 120)
        XCTAssertEqual(stats.timeLabel, "GNSS Track")
        figures.maxAltitudeM = 1126
        figures.flightTimeS = 112.4
        stats = TrajectoryStats(figures: figures, track: track)
        XCTAssertEqual(stats.maxAltitudeM, 1126)
        XCTAssertEqual(stats.timeS, 112.4)
        XCTAssertEqual(stats.timeLabel, "Flight Time")
    }
}
