import XCTest
@testable import TinkerRocketApp

/// BaroApogee: the saved summary's pad pressure and max altitude, by the
/// flight report's rules. Android's BaroApogeeTest pins the same cases.
final class BaroApogeeTests: XCTestCase {

    private let pad = 101_325.0
    private let stepUs: UInt32 = 2_000          // a 500 Hz barometer
    private let launchUs: UInt32 = 3_000_000

    private func pressure(atAltitude h: Double) -> Double {
        pad * pow(1.0 - h / 44_330.0, 5.255)
    }

    /// A 1,000 m flight: launch at 3 s, the top at 12 s, down at 20 m/s after,
    /// the motor's ignition pulling the bay 4 kPa down for the 40 ms before
    /// the launch flag and 0.1 s after it.
    private func trueAltitude(_ tUs: UInt32) -> Double {
        let t = Double(tUs) * 1e-6
        if t < 3 { return 0 }
        if t <= 12 { return 1000 - (1000.0 / 81.0) * (t - 12) * (t - 12) }
        return max(0, 1000 - 20 * (t - 12))
    }

    private func flight(pulseFromUs: UInt32? = nil, pulseToUs: UInt32 = 0,
                        strayAtUs: UInt32? = nil) -> [(time_us: UInt32, pressure: Double)] {
        var out: [(time_us: UInt32, pressure: Double)] = []
        var t: UInt32 = 0
        while t <= 30_000_000 {
            var h = trueAltitude(t)
            if let from = pulseFromUs, t >= from, t <= pulseToUs { h += 200 }   // the charge
            if let s = strayAtUs, t == s { h += 500 }
            var p = pressure(atAltitude: h)
            if t + 40_000 >= launchUs && t <= launchUs + 100_000 { p -= 4_000 }  // ignition
            out.append((t, p))
            t += stepUs
        }
        return out
    }

    private func nonSensor(_ tUs: UInt32, pyroStatus: UInt8 = 0,
                           apogeeFlags: UInt8 = 0) throws -> (time_us: UInt32, data: NonSensorDataSI) {
        var d = Data()
        func le<T: FixedWidthInteger>(_ v: T) {
            var x = v.littleEndian
            Swift.withUnsafeBytes(of: &x) { d.append(contentsOf: $0) }
        }
        le(tUs)
        for _ in 0..<5 { le(Int16(0)) }    // q0..q3, roll_cmd
        for _ in 0..<6 { le(Int32(0)) }    // positions, velocities
        d.append(contentsOf: [0, 0])       // flags, rocket_state
        le(Int16(0))                       // baro_alt_rate_dmps
        d.append(contentsOf: [pyroStatus, apogeeFlags])
        return (tUs, SensorConverter().convertNonSensor(try NonSensorData(from: d)))
    }

    // MARK: - The pad

    func testTheIgnitionIsNotThePad() throws {
        let g = try XCTUnwrap(BaroApogee.groundPressure(baro: flight(), launchUs: launchUs))
        XCTAssertEqual(g, pad, accuracy: 0.01)
        // The old rule, the last 100 samples before the flag, took 20 of the
        // ignition's and read 800 Pa low: 67 m.
        let old = flight().filter { $0.time_us < launchUs }.suffix(100).map(\.pressure)
        XCTAssertLessThan(old.reduce(0, +) / Double(old.count), pad - 700)
    }

    func testThePadIsTheTwoSecondsBeforeTheHoldoff() throws {
        // The weather moves the pad 40 Pa/s; the pad is 1.5 s before launch.
        let launch: UInt32 = 10_000_000
        let baro = stride(from: UInt32(0), through: launch, by: 10_000).map {
            ($0, 101_000.0 + 40.0 * Double($0) * 1e-6)
        }
        let g = try XCTUnwrap(BaroApogee.groundPressure(baro: baro, launchUs: launch))
        XCTAssertEqual(g, 101_000.0 + 40.0 * 8.5, accuracy: 0.5)
    }

    func testAShortPadUsesItsOldestSamples() throws {
        // The log starts 0.3 s before launch: nothing is 0.5 s old.
        let baro = stride(from: UInt32(2_700_000), through: 3_200_000, by: 10_000).map {
            ($0, $0 < 2_800_000 ? 100_000.0 : 96_000.0)
        }
        let g = try XCTUnwrap(BaroApogee.groundPressure(baro: baro, launchUs: 3_000_000))
        XCTAssertEqual(g, 100_000.0, accuracy: 0.01)
    }

    func testWithoutALaunchTheNewestHundredSamples() throws {
        let baro = (0..<120).map { (UInt32($0) * 10_000, $0 < 20 ? 90_000.0 : 100_000.0) }
        XCTAssertEqual(BaroApogee.groundPressure(baro: baro, launchUs: nil), 100_000.0)
        XCTAssertNil(BaroApogee.groundPressure(baro: [], launchUs: nil))
    }

    func testFileOrderDoesNotMatter() throws {
        let g1 = BaroApogee.groundPressure(baro: flight(), launchUs: launchUs)
        let g2 = BaroApogee.groundPressure(baro: Array(flight().reversed()), launchUs: launchUs)
        XCTAssertEqual(g1, g2)
    }

    // MARK: - The charges

    func testChargesFromTheDeploymentFlagAndTheFiredBits() throws {
        let ns = [
            try nonSensor(12_000_000),
            try nonSensor(12_500_000, apogeeFlags: 0x80),                       // deployed
            try nonSensor(12_700_000, pyroStatus: 0x08, apogeeFlags: 0x80),     // ch2 fired
            try nonSensor(12_800_000, pyroStatus: 0x08, apogeeFlags: 0x80),
        ]
        // ch2's bit rose at the end of its 200 ms pulse.
        XCTAssertEqual(BaroApogee.charges(nonSensor: ns, ascentChannels: []),
                       [12_500_000, 12_500_000])
        XCTAssertEqual(BaroApogee.charges(nonSensor: ns, ascentChannels: [2]), [12_500_000])
    }

    func testAStagingChannelIsNotACharge() throws {
        let ns = [try nonSensor(5_000_000, pyroStatus: 0x02)]   // ch1 fired
        XCTAssertEqual(BaroApogee.charges(nonSensor: ns, ascentChannels: [1]), [])
        XCTAssertEqual(BaroApogee.charges(nonSensor: ns, ascentChannels: []), [4_800_000])
    }

    /// The report takes the accelerometer's charge only if it came before the
    /// first recovery channel's fire: after it, it is the parachute's jerk.
    func testAMotorsOwnChargeCountsIfItCameFirst() throws {
        let main = [try nonSensor(40_200_000, pyroStatus: 0x02)]   // ch1 fired at 40 s
        XCTAssertEqual(BaroApogee.charges(nonSensor: main, ascentChannels: [], motorEjection: 12_000_000),
                       [12_000_000, 40_000_000])
        XCTAssertEqual(BaroApogee.charges(nonSensor: main, ascentChannels: [], motorEjection: 41_000_000), [40_000_000])
        XCTAssertEqual(BaroApogee.charges(nonSensor: main, ascentChannels: [1], motorEjection: 41_000_000), [41_000_000])
        XCTAssertEqual(BaroApogee.charges(nonSensor: [], ascentChannels: [], motorEjection: 12_000_000), [12_000_000])
    }

    // MARK: - The max

    func testTheChargePulseIsCutOut() throws {
        let baro = flight(pulseFromUs: 12_540_000, pulseToUs: 13_600_000)
        let rawMax = baro.map { BaroApogee.altitude(pressure: $0.pressure, groundPressure: pad) }.max()!
        XCTAssertGreaterThan(rawMax, 1_150)
        let m = try XCTUnwrap(BaroApogee.maxAltitude(baro: baro, groundPressure: pad,
                                                     charges: [12_500_000]))
        XCTAssertEqual(m, 1_000, accuracy: 0.5)
    }

    func testAStraySampleIsNotTheApogee() throws {
        let baro = flight(strayAtUs: 8_000_000)
        let m = try XCTUnwrap(BaroApogee.maxAltitude(baro: baro, groundPressure: pad, charges: []))
        XCTAssertEqual(m, 1_000, accuracy: 0.5)
    }

    func testFewerThanThreeSamplesLeftIsThePlainMaximum() throws {
        let baro: [(time_us: UInt32, pressure: Double)] = [
            (0, pressure(atAltitude: 10)),
            (1_000_000, pressure(atAltitude: 500)),
            (1_100_000, pressure(atAltitude: 900)),
        ]
        let m = try XCTUnwrap(BaroApogee.maxAltitude(baro: baro, groundPressure: pad,
                                                     charges: [1_050_000]))
        XCTAssertEqual(m, 900, accuracy: 0.01)
    }

    func testASparseBarometerIsNotSmoothed() {
        // 10 Hz: 0.1 s is one sample, so the running median is the samples.
        let y = [1.0, 5.0, 2.0, 4.0]
        let t = [0.0, 0.1, 0.2, 0.3]
        XCTAssertEqual(BaroApogee.runningMedianMax(y, times: t, widthS: 0.1), 5.0)
    }

    func testTheRunningMedianMatchesTheReports() {
        // 40 Hz → round(0.1 / 0.025) = 4 → 5 samples, edges padded.
        let y = [0.0, 9.0, 1.0, 2.0, 3.0, 2.0, 1.0, 0.0]
        let t = (0..<8).map { Double($0) * 0.025 }
        // Medians: [0,1,2,2,2,2,1,0] → 2.
        XCTAssertEqual(BaroApogee.runningMedianMax(y, times: t, widthS: 0.1), 2.0)
    }
}
