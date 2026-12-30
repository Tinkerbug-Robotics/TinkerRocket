import XCTest
@testable import TinkerRocketApp

/// What the dashboard's cards say of the newest frame, against the cases both
/// apps share (tests_cpp/fixtures/app_behavior/card_readings.json, whose
/// `_comment` is the format). Android twin: CardReadingsCasesTest.kt.
@MainActor
final class CardReadingsCasesTests: XCTestCase {

    private typealias Object = SharedCases.Object

    private func cases(_ list: String, atLeast count: Int, in file: Object) throws -> [Object] {
        let cases = try XCTUnwrap(file[list] as? [Object])
        XCTAssertGreaterThanOrEqual(cases.count, count, "the file lost its \(list) cases")
        return cases
    }

    private func pair(_ slot: PinnedRow.Slot) -> [String] { [slot.text, slot.level.rawValue] }
    private func pairs(_ figures: [FlightReading.Figure]) -> [[String]] { figures.map { [$0.label, $0.text] } }

    func testTheFlightCard() throws {
        let file = try SharedCases.file("card_readings.json")
        for one in try cases("flight", atLeast: 8, in: file) {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try SharedCases.telemetry(one, base: file)
            let units = SharedCases.units(one["units"])
            let got = FlightReading.of(t, phase: .of(t, relayed: false), units: units)
            XCTAssertEqual(pairs(got.large), one["large"] as? [[String]], name)
            XCTAssertEqual(pairs(got.small), one["small"] as? [[String]], name)
            // The top speed and the up or down rate never share a line.
            let labels = [got.large, got.small].map { $0.map(\.label) }
            for line in labels where line.contains("Max Speed") {
                XCTAssertFalse(line.contains("Vertical Speed") || line.contains("Descent Rate"), name)
            }
            XCTAssertEqual(Set((got.large + got.small).map(\.text)).subtracting(FlightReading.all(t, units: units).map(\.text)),
                           [], "\(name): the Details page has them all")
        }
    }

    func testTheBatteryCard() throws {
        let file = try SharedCases.file("card_readings.json")
        for one in try cases("battery", atLeast: 10, in: file) {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try SharedCases.telemetry(one, base: file)
            let got = BatteryReading.rocket(t, phase: .of(t, relayed: false))
            XCTAssertEqual(pair(got.volts), one["volts"] as? [String], name)
            XCTAssertEqual(got.word, one["word"] as? String, name)
            XCTAssertEqual(got.charge, one["charge"] as? String, name)
            XCTAssertEqual(got.note, one["note"] as? String, name)
        }
        for one in try cases("baseBattery", atLeast: 4, in: file) {
            let name = try XCTUnwrap(one["name"] as? String)
            var t = TelemetryData()
            t.bs_voltage = (one["bvol"] as? NSNumber)?.floatValue
            t.bs_soc = (one["bsoc"] as? NSNumber)?.floatValue
            let level = try XCTUnwrap(StatusLevel(rawValue: one["level"] as? String ?? ""), name)
            let got = BatteryReading.base(t, level: level)
            XCTAssertEqual(pair(got.volts), one["volts"] as? [String], name)
            XCTAssertEqual(got.word, one["word"] as? String, name)
            XCTAssertEqual(got.charge, one["charge"] as? String, name)
            XCTAssertNil(got.note, name)
        }
    }

    func testTheSatelliteLock() throws {
        let file = try SharedCases.file("card_readings.json")
        for one in try cases("gnss", atLeast: 9, in: file) {
            let name = try XCTUnwrap(one["name"] as? String)
            let t = try SharedCases.telemetry(one, base: file)
            XCTAssertEqual(pair(GnssReading.line(t, hadFix: one["hadFix"] as? Bool ?? false)), one["line"] as? [String], name)
            XCTAssertEqual(GnssReading.bar(t), one["bar"] as? String, name)
        }
    }

    func testTheRadioStrength() throws {
        let file = try SharedCases.file("card_readings.json")
        for one in try XCTUnwrap(file["strength"] as? [[Any]]) {
            XCTAssertEqual(StrengthReading.text((one[0] as? NSNumber)?.floatValue), one[1] as? String)
        }
        XCTAssertEqual(file["minWidth"] as? [String: String],
                       ["strength": StrengthReading.minWidth, "sats": GnssReading.barMinWidth])
    }
}

extension SharedCases {
    /// A case's frame and health word over the file's own, as in pinned_rows.json.
    static func telemetry(_ one: Object, base: Object) throws -> TelemetryData {
        var frame = try XCTUnwrap(base["frame"] as? Object)
        for (key, value) in one["frame"] as? Object ?? [:] {
            frame[key] = value is NSNull ? nil : value
        }
        if one["health"] as? String != "none" {
            let health = try XCTUnwrap(base["health"] as? Object)
                .merging(one["health"] as? Object ?? [:]) { _, own in own }
            frame["h"] = try healthWord(health)
        }
        return try JSONDecoder().decode(TelemetryData.self, from: JSONSerialization.data(withJSONObject: frame))
    }

    /// RocketComputerTypes.h, SH_*_SHIFT.
    private static func healthWord(_ health: Object) throws -> Int {
        let code = ["na": 0, "ok": 1, "degraded": 2, "bad": 3]
        var h = 0
        for (key, shift) in ["baro": 0, "imu": 2, "ekf": 4, "mag": 6, "gnss": 8, "batt": 10, "storage": 20, "absent": 22] {
            h |= try XCTUnwrap(code[try XCTUnwrap(health[key] as? String, key)]) << shift
        }
        for (key, shift) in ["pyro": 12, "measured": 24] {
            for (i, state) in try XCTUnwrap(health[key] as? [String]).enumerated() {
                h |= try XCTUnwrap(code[state]) << (shift + i * 2)
            }
        }
        return h
    }
}
