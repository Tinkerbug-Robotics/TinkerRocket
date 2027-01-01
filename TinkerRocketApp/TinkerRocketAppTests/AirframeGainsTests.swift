import XCTest
@testable import TinkerRocketApp

/// The cases that the Python original writes and both apps are checked against
/// (tests_cpp/fixtures/app_behavior/airframe_gains.json).
struct AirframeCases: Decodable {
    struct Case: Decodable {
        let name: String
        let airframe: Airframe
        let flight: Flight
        let expect: Expect
    }

    struct Flight: Decodable {
        let posGain, velGain, startDelay, startSpeed, minSpeed: Double

        var inputs: AirframeGains.Flight {
            AirframeGains.Flight(posGain: posGain, velGain: velGain, startDelay: startDelay, startSpeed: startSpeed,
                                 minSpeed: minSpeed)
        }
    }

    /// Either a problem, or all the others.
    struct Expect: Decodable {
        struct Gains: Decodable { let accelToFin, gainFallSpeed, rateDamp, boostTilt: Double }
        struct Motor: Decodable {
            let name: String
            let ok: Bool
            let damping, damping_speed, reserve, reserve_speed: Double
        }
        let problem: String?
        let gains: Gains?
        let factor: Double?
        /// nil: the rocket keeps its own.
        let maxFin: Double?
        let motors: [Motor]?
        let ok: Bool?
        let calibers: Double?
        let motorLines: [String]?
    }

    let texts: [String: String]
    let cases: [Case]

    static let file: URL = {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/airframe_gains.json")
    }()

    static func read() throws -> AirframeCases {
        try JSONDecoder().decode(AirframeCases.self, from: Data(contentsOf: file))
    }

    static func named(_ start: String) throws -> Case {
        try XCTUnwrap(read().cases.first { $0.name.hasPrefix(start) }, "no case \(start)")
    }
}

/// The steering gains worked out from an airframe's numbers.
@MainActor
final class AirframeGainsTests: XCTestCase {

    func testEveryCaseOfTheSharedTable() throws {
        let cases = try AirframeCases.read().cases
        XCTAssertGreaterThanOrEqual(cases.count, 19, "the table lost its cases")
        for one in cases {
            let name = one.name, expect = one.expect
            switch AirframeGains.workOut(one.airframe, one.flight.inputs) {
            case .problem(let why):
                XCTAssertEqual(why.rawValue, expect.problem, name)
            case .worked(let result):
                XCTAssertNil(expect.problem, name)
                let gains = try XCTUnwrap(expect.gains, name), motors = try XCTUnwrap(expect.motors, name)
                XCTAssertEqual(result.gains, AirframeGains.Gains(accelToFin: gains.accelToFin,
                                                                 gainFallSpeed: gains.gainFallSpeed,
                                                                 rateDamp: gains.rateDamp,
                                                                 boostTilt: gains.boostTilt), name)
                XCTAssertEqual(result.factor, expect.factor, name)
                XCTAssertEqual(result.maxFin, expect.maxFin, name)
                XCTAssertEqual(result.ok, expect.ok, name)
                XCTAssertEqual(result.motorLines, expect.motorLines, name)
                XCTAssertEqual(result.calibers, try XCTUnwrap(expect.calibers), accuracy: 2e-3, name)
                XCTAssertEqual(result.motors.map(\.name), motors.map(\.name), name)
                XCTAssertEqual(result.motors.map(\.ok), motors.map(\.ok), name)
                for (motor, want) in zip(result.motors, motors) {
                    XCTAssertEqual(motor.damping, want.damping, accuracy: 2e-3, name)
                    XCTAssertEqual(motor.dampingSpeed, want.damping_speed, accuracy: 2e-3, name)
                    XCTAssertEqual(motor.reserve, want.reserve, accuracy: 2e-3, name)
                    XCTAssertEqual(motor.reserveSpeed, want.reserve_speed, accuracy: 2e-3, name)
                }
            }
        }
    }

    func testTheTextsAreTheSharedOnes() throws {
        let texts = Dictionary(uniqueKeysWithValues: AirframeGains.Message.allCases.map { ($0.rawValue, $0.text) })
        XCTAssertEqual(texts, try AirframeCases.read().texts)
    }

    /// Without thrust the airframe's own motion has a root at 0, and with a Pos
    /// Gain of 0 the steered one's has, too: neither may spoil the others.
    func testRootsAreFoundBesideOneAtZero() throws {
        // s (s + 300) (s² + 4 s + 100)
        let roots = AirframeGains.roots([1, 304, 1300, 30000, 0], scale: 10)
        XCTAssertEqual(roots.count, 4)
        let swing = 96.0.squareRoot()
        let want: [(re: Double, im: Double)] = [(-300, 0), (-2, swing), (-2, -swing), (0, 0)]
        for one in want {
            XCTAssertTrue(roots.contains { abs($0.re - one.re) < 1e-9 && abs($0.im - one.im) < 1e-9 }, "\(one) in \(roots)")
        }

        let one = try AirframeCases.named("67 mm rocket")
        var flight = one.flight.inputs
        flight.posGain = 0
        guard case .worked(let result) = AirframeGains.workOut(one.airframe, flight) else { return XCTFail("a problem") }
        XCTAssertTrue(result.ok)
        XCTAssertTrue(result.motors.allSatisfy { $0.damping > 0 && $0.reserve > 2 }, "\(result.motors)")
    }

    /// A number that is none counts as one that is missing.
    func testNumbersThatAreNotFinite() throws {
        let airframe = try AirframeCases.named("3 in testbed").airframe
        for bad in [Double.nan, .infinity, -1, 0] {
            var changed = airframe
            changed.tabForceN = bad
            XCTAssertEqual(AirframeGains.problem(changed), .missing, "\(bad)")
            changed = airframe
            changed.motors[1].topSpeed = bad
            XCTAssertEqual(AirframeGains.problem(changed), .motorMissing, "\(bad)")
        }
        XCTAssertNil(AirframeGains.problem(airframe))
    }
}
