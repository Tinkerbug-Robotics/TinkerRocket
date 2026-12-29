import XCTest
@testable import TinkerRocketApp

/// MotorEjection: a motor's own charge in the accelerometer, by the flight
/// report's rule. Android's MotorEjectionTest pins the same cases; both run the
/// example flights in FlightNumbersTests.
final class MotorEjectionTests: XCTestCase {

    private let launchUs: Int64 = 3_000_000
    private let landedUs: Int64 = 30_000_000

    /// 1 kHz: the pad to 3 s, 6 g of thrust to 4 s, a coast, a parachute from
    /// 9 s. `knocks`: how hard, at those times.
    private func imu(knocks: [Int64: Double] = [:], burns: [ClosedRange<Int64>] = [],
                     coast: (Int64) -> Double = { _ in 0.3 }) -> [MotorEjection.Sample] {
        stride(from: Int64(0), through: 32_000_000, by: 1_000).map { t in
            let along: Double
            if burns.contains(where: { $0.contains(t) }) {
                along = 5
            } else if t < launchUs || t > 9_000_000 {
                along = 1
            } else {
                along = t <= 4_000_000 ? 6 : -coast(t)
            }
            return MotorEjection.Sample(t: t, along: along, total: knocks[t] ?? abs(along))
        }
    }

    private func charge(_ imu: [MotorEjection.Sample], ascentFires: [Int64] = []) -> Int64? {
        MotorEjection.charge(imu: imu, launchUs: launchUs, landedUs: landedUs, ascentFires: ascentFires)
    }

    /// Dated at its own peak; the parachute's jerk after it was harder.
    func testTheFirstChargeNotTheHardestKnock() {
        XCTAssertEqual(charge(imu(knocks: [8_000_000: 12, 8_003_000: 40, 8_500_000: 90, 31_000_000: 150])), 8_003_000)
    }

    func testAFlightWithoutAChargeHasNone() {
        XCTAssertNil(charge(imu()))
        XCTAssertNil(charge(imu(knocks: [8_000_000: 3.9])), "under 4 g")
        XCTAssertNil(charge(imu(knocks: [29_500_000: 150])), "the landing, before its flag")
        XCTAssertNil(charge(imu(knocks: [4_100_000: 40])), "at the burnout")
        XCTAssertNil(charge(imu().map { MotorEjection.Sample(t: $0.t, along: 1, total: 1) }), "never left the pad")
        XCTAssertNil(charge([]))
    }

    /// The air holds a fast rocket back at more than 4 g.
    func testTheDragOfAFastCoastIsNotACharge() {
        let drag: (Int64) -> Double = { max(0.3, 10 - 2.5 * (Double($0) * 1e-6 - 4)) }
        XCTAssertNil(charge(imu(coast: drag)))
        XCTAssertEqual(charge(imu(knocks: [8_800_000: 60], coast: drag)), 8_800_000)
    }

    /// A bench recording: the whole log is searched.
    func testWithoutALaunchOrALanding() {
        XCTAssertEqual(MotorEjection.charge(imu: imu(knocks: [8_000_000: 40]), launchUs: nil, landedUs: nil), 8_000_000)
    }

    /// A second motor, lit by a channel that fired at 5 s, burns from 5.3 to
    /// 6.3 s. Its light and the stage's own charge are knocks too.
    func testAStagingIsNotTheEjection() {
        let staged = imu(knocks: [5_005_000: 30, 5_300_000: 20, 8_000_000: 40], burns: [5_300_000...6_300_000])
        XCTAssertEqual(charge(staged), 5_005_000)
        XCTAssertEqual(charge(staged, ascentFires: [5_000_000]), 8_000_000)
        XCTAssertNil(charge(staged.filter { !(6_200_000...6_400_000).contains($0.t) }, ascentFires: [5_000_000]),
                     "the log lost the second burn's end")
        // A channel that lit nothing: its jolt is over within half a second.
        XCTAssertEqual(charge(imu(knocks: [5_005_000: 30, 5_600_000: 20, 8_000_000: 40]), ascentFires: [5_000_000]),
                       8_000_000)
    }
}
