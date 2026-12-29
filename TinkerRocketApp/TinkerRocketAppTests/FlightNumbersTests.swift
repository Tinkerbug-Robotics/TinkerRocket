import XCTest
@testable import TinkerRocketApp

/// The numbers a flight's summary holds (#2157, T08-S8), against the web flight
/// report's for the flights in this repository
/// (tests_cpp/fixtures/app_behavior/flight_numbers.json; the Android suite runs
/// the same file, FlightNumbersTest.kt).
final class FlightNumbersTests: XCTestCase {

    private struct File: Decodable {
        let within, altitude_within_m: Double
        let logs: [Log]
    }
    private struct Log: Decodable {
        let log: String
        let max_altitude_m, max_accel_g, flight_time_s, descent_main_mps: Double
        let descent_drogue_mps: Double?
        let landing: [Double]
    }

    private var root: URL {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url
    }

    func testTheNumbersAreTheFlightReports() throws {
        let file = try JSONDecoder().decode(File.self, from: Data(contentsOf: root.appendingPathComponent(
            "tests_cpp/fixtures/app_behavior/flight_numbers.json")))
        for f in file.logs {
            let s = try CSVGenerator().summary(of: root.appendingPathComponent(f.log))
            func check(_ value: Double?, _ report: Double, _ what: String) throws {
                XCTAssertEqual(try XCTUnwrap(value, "\(f.log): \(what)"), report, accuracy: report * file.within, "\(f.log): \(what)")
            }
            XCTAssertEqual(try XCTUnwrap(s.max_altitude_m), f.max_altitude_m, accuracy: file.altitude_within_m, f.log)
            try check(s.descent_rate_main_mps, f.descent_main_mps, "descent")
            if let drogue = f.descent_drogue_mps {
                try check(s.descent_rate_drogue_mps, drogue, "under the drogue")
            } else {
                XCTAssertNil(s.descent_rate_drogue_mps, f.log)
            }
            XCTAssertEqual(try XCTUnwrap(s.max_thrust_accel_mps2) / 9.80665, f.max_accel_g, accuracy: 0.002, f.log)
            XCTAssertEqual(try XCTUnwrap(s.flight_time_s), f.flight_time_s, accuracy: 0.002, f.log)
            XCTAssertEqual(try XCTUnwrap(s.landing).lat, f.landing[0], accuracy: 1e-5, f.log)
            XCTAssertEqual(try XCTUnwrap(s.landing).lon, f.landing[1], accuracy: 1e-5, f.log)
            XCTAssertEqual(s.landing?.landed, true, f.log)
            XCTAssertEqual(s.pyro_events, [], "\(f.log): none fired, which is not the same as not known")
            XCTAssertEqual(s.summary_version, 3)
        }
    }

    // MARK: - What those flights don't show

    private let pad = 101_325.0
    private let launchUs: UInt32 = 3_000_000

    /// Up to 1,000 m at 12 s, then down at 20 m/s, and at 5 m/s under 200 m.
    private func height(_ tUs: UInt32) -> Double {
        let t = Double(tUs) * 1e-6
        if t < 3 { return 0 }
        if t <= 12 { return 1000 - (1000.0 / 81.0) * (t - 12) * (t - 12) }
        return t <= 52 ? 1000 - 20 * (t - 12) : max(0, 200 - 5 * (t - 52))
    }

    /// Charges whose pressure reads as 200 m of height for a second.
    private func baro(charges: [UInt32] = []) -> FlightNumbers.Pressures {
        stride(from: UInt32(0), through: 95_000_000, by: 10_000).map { t in
            let pulse = charges.contains { t >= $0 && t <= $0 + 1_000_000 }
            return (t, pad * pow(1 - (height(t) + (pulse ? 200 : 0)) / 44_330, 5.255))
        }
    }

    func testAMainAfterADrogueHasItsOwnRate() {
        // Landed at 92 s: the halves are 12 to 52 s and 52 to 92 s.
        let r = FlightNumbers.descentRates(baro: baro(charges: [12_100_000]), groundPressure: pad, launchUs: launchUs,
                                           landedUs: 92_000_000, charges: [12_100_000])
        XCTAssertEqual(r.drogue ?? 0, 20, accuracy: 0.5)   // the pulse outlasts the first second
        XCTAssertEqual(r.main ?? 0, 5, accuracy: 0.1)
    }

    /// The barometer's highest point can be the edge of a charge's cut.
    func testTheGnssTimesTheApogeeIfItAgreesWithTheBarometer() throws {
        // 10 Hz, over the top `at` seconds in; a glitch before the climb.
        func gnss(topAt: Double) -> [(time_us: UInt32, data: GNSSDataSI)] {
            stride(from: 0.0, to: 30, by: 0.1).map { t in
                let climb = t < 3 ? (t == 1 ? -5 : 0) : 10 * (topAt - t) + 0.5
                let us = UInt32((t * 1e6).rounded())
                return (us, GNSSDataSI(time_us: us, year: 2026, month: 1, day: 1, hour: 0, minute: 0, second: 0,
                                       milli_second: 0, fix_mode: 3, num_sats: 12, pdop: 1, lat: 40, lon: -74, alt: 0,
                                       vel_e: 0, vel_n: 0, vel_u: climb, h_acc: 1, v_acc: 1))
            }
        }
        // The barometer's top is at 12 s.
        func rates(_ gnss: [(time_us: UInt32, data: GNSSDataSI)]) -> Double {
            FlightNumbers.descentRates(baro: baro(), gnss: gnss, groundPressure: pad, launchUs: launchUs,
                                       landedUs: 92_000_000, charges: []).drogue ?? 0
        }
        let alone = rates([])
        XCTAssertNotEqual(rates(gnss(topAt: 13)), alone, "1 s off: the GNSS's")
        XCTAssertEqual(rates(gnss(topAt: 14)), alone, "2 s off: the barometer's")
        XCTAssertEqual(rates(Array(gnss(topAt: 13).prefix(5))), alone, "too few to tell")
    }

    func testTooShortOrTooLowAFlightHasNoRate() {
        let low = FlightNumbers.descentRates(baro: baro().map { ($0.time_us, pad) }, groundPressure: pad,
                                             launchUs: launchUs, landedUs: 92_000_000, charges: [])
        XCTAssertNil(low.drogue)
        XCTAssertNil(low.main)
        let short = FlightNumbers.descentRates(baro: baro(), groundPressure: pad,
                                               launchUs: launchUs, landedUs: 15_000_000, charges: [])
        XCTAssertNil(short.main)
    }

    private func nonSensor(_ tUs: UInt32, fired: UInt8 = 0) throws -> (time_us: UInt32, data: NonSensorDataSI) {
        var d = Data()
        withUnsafeBytes(of: tUs.littleEndian) { d.append(contentsOf: $0) }
        d.append(Data(count: 10 + 24 + 2 + 2))   // attitude, positions, flags, rate
        d.append(contentsOf: [fired, 0])
        return (tUs, SensorConverter().convertNonSensor(try NonSensorData(from: d)))
    }

    /// The bit comes up when the 0.2 s pulse ends; the charge's own pressure
    /// and an earlier one's stay out of the height.
    func testAFireHasItsTimeAndTheHeightJustBeforeIt() throws {
        // Channel 1 at 12.1 s; channel 2 at 12.6 s, inside the first one's
        // pulse; channel 4 at 50 s.
        let log = [try nonSensor(2_000_000), try nonSensor(12_300_000, fired: 0x02), try nonSensor(12_800_000, fired: 0x0A),
                   try nonSensor(50_200_000, fired: 0x8A)]
        let charges: [Int64] = [12_100_000, 12_600_000, 50_000_000]
        let events = FlightNumbers.pyroEvents(nonSensor: log, baro: baro(charges: [12_100_000, 50_000_000]),
                                              groundPressure: pad, launchUs: launchUs, charges: charges)
        XCTAssertEqual(events.map(\.ch), [1, 2, 4])
        XCTAssertEqual(events.map { $0.fired_time_s ?? 0 }, [9.1, 9.6, 47])
        guard events.count == 3 else { return }
        XCTAssertEqual(events[0].fired_alt_agl_m ?? 0, 999, accuracy: 2)
        XCTAssertEqual(events[1].fired_alt_agl_m ?? 0, 1000, accuracy: 2)   // the last reading before the first charge
        XCTAssertEqual(events[2].fired_alt_agl_m ?? 0, 240, accuracy: 2)
    }

    /// A bit left up from a ground test, or a log without a barometer.
    func testAFireBeforeLaunchIsNotOfThisFlight() throws {
        let events = FlightNumbers.pyroEvents(nonSensor: [try nonSensor(1_000_000, fired: 0x02), try nonSensor(9_000_000, fired: 0x0A)],
                                              baro: [], groundPressure: nil, launchUs: launchUs, charges: [])
        XCTAssertEqual(events, [FlightPyroEvent(ch: 2, fired_time_s: 5.8, fired_alt_agl_m: nil)])
    }

    func testTheThrustIsWhatTheRocketHeldNotAShock() {
        // 60 m/s² for a second at 1 kHz, with a 3 ms knock of 400.
        let along = stride(from: UInt32(2_900_000), to: 6_000_000, by: 1_000).map { t in
            (t, t < 3_000_000 || t > 4_000_000 ? 9.8 : (3_500_000...3_502_000).contains(t) ? 400 : 60)
        }
        XCTAssertEqual(FlightNumbers.maxThrustAccel(along: along, launchUs: launchUs, burnoutUs: 4_100_000,
                                                    apogeeUs: nil, charges: []), 60)
        XCTAssertNil(FlightNumbers.maxThrustAccel(along: along, launchUs: launchUs, burnoutUs: nil, apogeeUs: nil, charges: []),
                     "nothing says where the thrust ended")
    }
}
