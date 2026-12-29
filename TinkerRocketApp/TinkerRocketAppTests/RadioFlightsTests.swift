import XCTest
@testable import TinkerRocketApp

/// The flights in a base station's log (#2157, T08-S12). Android's
/// RadioFlightsTest has the same cases.
final class RadioFlightsTests: XCTestCase {

    private func row(_ s: Double, rocket: Int = 1, launch: Bool = true, landed: Bool = false, slow: Bool = false,
                     alt: Double = 0, speed: Double = 0, fix: Bool = true, y: Double = 0) -> BSLogCSVGenerator.Row {
        var r = BSLogCSVGenerator.Row()
        r.timeMs = UInt32(s * 1000)
        r.rocketId = rocket
        r.launch = launch ? 1 : 0
        r.landed = landed ? 1 : 0
        r.frame = slow ? "slow" : "fast"
        (r.maxAlt, r.maxSpeed) = (alt, speed)
        r.numSats = fix ? 9 : 0
        (r.ecefX, r.ecefY, r.ecefZ) = (6_378_137, y, 0)   // on the equator, y meters east of Greenwich
        return r
    }

    func testOneFlightFromThePadToTheGround() throws {
        let flights = RadioFlights.find(in: [
            row(0, launch: false, slow: true, alt: 3), row(10), row(11, slow: true, alt: 200, speed: 90),
            row(30, slow: true, alt: 900, speed: 150), row(100, y: 500), row(130, landed: true, y: 600),
            row(131, landed: true, slow: true, alt: 900, speed: 150),
            row(170, landed: true, y: 605), row(400, landed: true, y: 2_000),   // carried back
        ])
        let f = try XCTUnwrap(flights.first)
        XCTAssertEqual(flights.count, 1)
        XCTAssertEqual([f.max_altitude_m, f.max_speed_mps, f.flight_time_s], [900, 150, 120])
        XCTAssertEqual(f.landing?.landed, true)
        XCTAssertEqual(try XCTUnwrap(f.landing).lon, 605 / 6_378_137 * 180 / .pi, accuracy: 1e-8)
    }

    /// No landing heard: no flight time, and the position is the last heard.
    func testALogThatEndsInTheAir() throws {
        let f = try XCTUnwrap(RadioFlights.find(in: [row(0, launch: false), row(10), row(20, y: 40), row(21, fix: false)]).first)
        XCTAssertNil(f.flight_time_s)
        XCTAssertNil(f.max_altitude_m, "no slow frame arrived, so it was never heard: not 0")
        XCTAssertEqual(f.landing?.landed, false)
        XCTAssertGreaterThan(try XCTUnwrap(f.landing).lon, 0)
    }

    /// Logging began after the launch, so when that was isn't known.
    func testALogThatBeginsInTheAir() throws {
        let f = try XCTUnwrap(RadioFlights.find(in: [row(5, slow: true, alt: 50, speed: 1), row(60, landed: true)]).first)
        XCTAssertNil(f.flight_time_s)
        XCTAssertEqual(f.max_altitude_m, 50)
    }

    func testTwoRocketsAndTwoFlightsOfOne() {
        let flights = RadioFlights.find(in: [
            row(0, launch: false), row(0, rocket: 2, launch: false),
            row(10), row(12, rocket: 2), row(13, slow: true, alt: 100), row(14, rocket: 2, slow: true, alt: 700),
            row(50, landed: true), row(80, launch: false), row(90), row(91, slow: true, alt: 300),
        ])
        XCTAssertEqual(flights.map(\.rocket_id), [1, 2, 1])
        XCTAssertEqual(flights.map(\.max_altitude_m), [100, 700, 300])
        XCTAssertEqual(flights.map(\.flight_time_s), [40, nil, nil])
    }

    func testNothingFlew() {
        XCTAssertEqual(RadioFlights.find(in: [row(0, launch: false), row(1, launch: false)]), [])
    }
}
