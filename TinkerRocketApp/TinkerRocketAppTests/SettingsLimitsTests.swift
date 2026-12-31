import XCTest
@testable import TinkerRocketApp

/// The settings the app does not send because the flight computer would refuse
/// them, against the table both apps and a firmware test share
/// (tests_cpp/fixtures/app_behavior/settings_limits.json). Pyro channels have
/// their own rule and tests (PyroTriggerRuleTests).
@MainActor
final class SettingsLimitsTests: XCTestCase {

    private struct Table: Decodable {
        struct Case: Decodable {
            let group: String
            let set: [String: Value]
            let reason: String?
        }
        let cases: [Case]
    }

    private enum Value: Decodable {
        case number(Double)
        case flag(Bool)
        case waypoints([[Float]])

        init(from decoder: Decoder) throws {
            let c = try decoder.singleValueContainer()
            if let flag = try? c.decode(Bool.self) {
                self = .flag(flag)
            } else if let number = try? c.decode(Double.self) {
                self = .number(number)
            } else {
                self = .waypoints(try c.decode([[Float]].self))
            }
        }
    }

    private static let table: URL = {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/settings_limits.json")
    }()

    /// The numbers the table changes. Set directly: decoding a settings file
    /// would turn an antenna offset out of range into Unknown.
    private static let numbers: [String: (inout RocketProfile, Double) -> Void] = [
        "servoBias1": { $0.servoBias1 = Int16($1) },
        "servoBias4": { $0.servoBias4 = Int16($1) },
        "servoHz": { $0.servoHz = Int16($1) },
        "servoMinUs": { $0.servoMinUs = Int16($1) },
        "servoMaxUs": { $0.servoMaxUs = Int16($1) },
        "finTravelDeg": { $0.finTravelDeg = Float($1) },
        "pidKp": { $0.pidKp = Float($1) },
        "pidKi": { $0.pidKi = Float($1) },
        "pidKd": { $0.pidKd = Float($1) },
        "pidMinCmd": { $0.pidMinCmd = Float($1) },
        "pidMaxCmd": { $0.pidMaxCmd = Float($1) },
        "rollDelayMs": { $0.rollDelayMs = UInt16($1) },
        "rateCapDps": { $0.rateCapDps = Float($1) },
        "kpAngle": { $0.kpAngle = Float($1) },
        "integralSepThreshold": { $0.integralSepThreshold = Float($1) },
        "rollMinSpeedMps": { $0.rollMinSpeedMps = Float($1) },
        "pnNavGain": { $0.pnNavGain = Float($1) },
        "pnMaxAccel": { $0.pnMaxAccel = Float($1) },
        "pnAccelToFin": { $0.pnAccelToFin = Float($1) },
        "pnMaxFinDeg": { $0.pnMaxFinDeg = Float($1) },
        "pnMinSpeed": { $0.pnMinSpeed = Float($1) },
        "pnTargetAltM": { $0.pnTargetAltM = Float($1) },
        "pnTargetMode": { $0.pnTargetMode = UInt8($1) },
        "pnTargetE": { $0.pnTargetE = Float($1) },
        "pnTargetN": { $0.pnTargetN = Float($1) },
        "pnKpPos": { $0.pnKpPos = Float($1) },
        "pnKdVel": { $0.pnKdVel = Float($1) },
        "pnGuidanceLaw": { $0.pnFlightStabilizationLaw = UInt8($1) },
        "pnTiltLimitBoostDeg": { $0.pnTiltLimitBoostDeg = Float($1) },
        "pnTiltLimitCoastDeg": { $0.pnTiltLimitCoastDeg = Float($1) },
        "pnGainFallSpeed": { $0.pnGainFallSpeed = Float($1) },
        "pnRateDamp": { $0.pnRateDamp = Float($1) },
        "pnBoostTilt": { $0.pnBoostTilt = Float($1) },
        "pnFinPulseDeg": { $0.pnFinPulseDeg = Float($1) },
        "antennaXMm": { $0.antennaXMm = Int16($1) },
        "antennaYMm": { $0.antennaYMm = Int16($1) },
        "antennaZMm": { $0.antennaZMm = Int16($1) },
    ]

    private static let flags: [String: WritableKeyPath<RocketProfile, Bool>] = [
        "useAngleControl": \.useAngleControl,
        "guidanceEnabled": \.flightStabilizationEnabled,
        "antennaOffsetKnown": \.antennaOffsetKnown,
    ]

    func testEveryCaseOfTheSharedTable() throws {
        let table = try JSONDecoder().decode(Table.self, from: Data(contentsOf: Self.table))
        XCTAssertGreaterThanOrEqual(table.cases.count, 142, "the table lost its cases")
        for one in table.cases {
            let group = try XCTUnwrap(ConfigGroup(rawValue: one.group))
            var settings = RocketProfile.makeDefault(name: "")
            for (field, value) in one.set {
                switch value {
                case .number(let number):
                    try XCTUnwrap(Self.numbers[field], "no field \(field)")(&settings, number)
                case .flag(let flag):
                    settings[keyPath: try XCTUnwrap(Self.flags[field], "no field \(field)")] = flag
                case .waypoints(let list):
                    XCTAssertEqual(field, "rollWaypoints")
                    settings.rollWaypoints = list.map { RollWaypoint(timeSeconds: $0[0], angleDeg: $0[1]) }
                }
            }
            XCTAssertEqual(SettingsLimits.refusal(group, settings), one.reason, "\(one)")
            XCTAssertEqual(SettingsLimits.refuses(group, settings), one.reason != nil, "\(one)")
            // The other groups are at the factory default, which every rocket takes.
            for other in ConfigGroup.allCases where other != group {
                XCTAssertNil(SettingsLimits.notSentText(other, settings), "\(one)")
            }
        }
    }

    /// A number that is not finite is in no range, and gets the reason one out
    /// of range gets.
    func testNumbersThatAreNotFinite() {
        func reason(_ group: ConfigGroup, _ change: (inout RocketProfile) -> Void) -> String? {
            var settings = RocketProfile.makeDefault(name: "")
            change(&settings)
            return SettingsLimits.refusal(group, settings)
        }
        let fields: [(ConfigGroup, String, WritableKeyPath<RocketProfile, Float>)] = [
            (.servo, "Fin Travel must be at least 2°", \.finTravelDeg),
            (.pid, "Kp, Ki and Kd can't be below 0", \.pidKp),
            (.pid, "Kp, Ki and Kd can't be below 0", \.pidKi),
            (.pid, "Kp, Ki and Kd can't be below 0", \.pidKd),
            (.pid, "Min Deflection must be below 0 and Max Deflection above 0, up to 90° each way", \.pidMinCmd),
            (.pid, "Min Deflection must be below 0 and Max Deflection above 0, up to 90° each way", \.pidMaxCmd),
            (.rollControl, "Rate Cap must be above 0, up to 2000°/s", \.rateCapDps),
            (.rollControl, "Angle Gain must be above 0, up to 100", \.kpAngle),
            (.rollControl, "Anti-Windup must be 0 to 2000°/s", \.integralSepThreshold),
            (.rollControl, "Activation Speed must be 0 to 300 m/s", \.rollMinSpeedMps),
            (.flightStabilization, "Nav Gain must be above 0, up to 20", \.pnNavGain),
            (.flightStabilization, "Max Accel must be above 0, up to 200 m/s²", \.pnMaxAccel),
            (.flightStabilization, "Accel→Fin must be above 0, up to 100", \.pnAccelToFin),
            (.flightStabilization, "Max Fin must be above 0, up to 60°", \.pnMaxFinDeg),
            (.flightStabilization, "Min Speed must be 0 to 200 m/s", \.pnMinSpeed),
            (.flightStabilization, "Pos Gain must be above 0, up to 10", \.pnKpPos),
            (.flightStabilization, "Vel Gain must be above 0, up to 10", \.pnKdVel),
            (.flightStabilization, "Target Altitude must be above 0", \.pnTargetAltM),
            (.flightStabilization, "the tilt limits must be above 0, up to 60°", \.pnTiltLimitBoostDeg),
            (.flightStabilization, "the tilt limits must be above 0, up to 60°", \.pnTiltLimitCoastDeg),
            (.flightStabilization, "Gain Falls Above must be 0 (off), or 20 to 400 m/s", \.pnGainFallSpeed),
            (.flightStabilization, "Rate Damping must be 0 to 200", \.pnRateDamp),
            (.flightStabilization, "Boost Tilt Hold must be 0 to 200", \.pnBoostTilt),
            (.flightStabilization, "Fin Pulses must be 0 to 15°", \.pnFinPulseDeg),
        ]
        for value in [Float.nan, .infinity, -.infinity] {
            for (group, text, field) in fields {
                XCTAssertEqual(reason(group) { $0[keyPath: field] = value }, text, "\(value)")
            }
            for aim in [\RocketProfile.pnTargetE, \.pnTargetN] {
                XCTAssertEqual(reason(.flightStabilization) { $0.pnTargetMode = 1; $0[keyPath: aim] = value },
                               "the aim point must be within 100 m of the pad", "\(value)")
            }
            XCTAssertEqual(reason(.rollProfile) { $0.rollWaypoints = [RollWaypoint(timeSeconds: value, angleDeg: 0)] },
                           "each Time must be 0 to 600 s, and not before the one above it", "\(value)")
            XCTAssertEqual(reason(.rollProfile) { $0.rollWaypoints = [RollWaypoint(timeSeconds: 0, angleDeg: value)] },
                           "each Angle must be within 720° either way", "\(value)")
        }
    }

    // MARK: - What the sync line and the settings say

    func testTheTexts() {
        var settings = RocketProfile.makeDefault(name: "")
        for group in ConfigGroup.allCases {
            XCTAssertNil(SettingsLimits.notSentText(group, settings))
            XCTAssertNil(SettingsLimits.refusedText(group, settings))
        }

        settings.servoHz = 30
        XCTAssertEqual(SettingsLimits.notSentText(.servo, settings),
                       "Servo not sent: Frequency must be 40 to 400 Hz. Change it in the rocket's settings.")
        XCTAssertEqual(SettingsLimits.refusedText(.servo, settings),
                       "Frequency must be 40 to 400 Hz. Not sent until it is changed.")
        settings.rollWaypoints = [RollWaypoint(timeSeconds: 601, angleDeg: 0)]
        XCTAssertEqual(SettingsLimits.refusedText(.rollProfile, settings),
                       "Each Time must be 0 to 600 s, and not before the one above it. Not sent until it is changed.")
        settings.antennaOffset = AntennaOffset(known: true, xMm: 2001, yMm: 0, zMm: 0)
        XCTAssertEqual(SettingsLimits.notSentText(.antennaOffset, settings),
                       "GNSS antenna offset not sent: Board X, Y and Z must be within 2000 mm either way. "
                           + "Change it in the rocket's settings.")
    }

    /// Of the groups asked about, the pyro channels first and then in table
    /// order: the first is the reason the sync line gives.
    func testWhatIsNotSentAndWhy() {
        var settings = RocketProfile.makeDefault(name: "")
        XCTAssertEqual(SettingsLimits.notSent(Set(ConfigGroup.allCases), settings), [])
        settings.servoHz = 30
        settings.pidKp = -1
        settings.pyro2Enabled = true
        settings.pyro2TriggerValue = 200
        let all = SettingsLimits.notSent(Set(ConfigGroup.allCases), settings)
        XCTAssertEqual(all.map(\.group), [.pyro, .servo, .pid])
        XCTAssertEqual(all.map(\.why), [.pyro, .servo, .pid].map { SettingsLimits.notSentText($0, settings) })
        XCTAssertEqual(SettingsLimits.notSent([.pid, .camera], settings).map(\.group), [.pid])
        XCTAssertEqual(SettingsLimits.notSent([], settings), [])
    }

    /// Pyro channels have their own rule, and its own words.
    func testThePyroChannelsKeepTheirRule() {
        var settings = RocketProfile.makeDefault(name: "")
        settings.pyro2TriggerMode = PyroTriggerRule.modeAltitudeOnDescent
        settings.pyro2TriggerValue = 10
        XCTAssertFalse(SettingsLimits.refuses(.pyro, settings), "a channel that is off is never checked")
        settings.pyro2Enabled = true
        XCTAssertTrue(SettingsLimits.refuses(.pyro, settings))
        XCTAssertNil(SettingsLimits.refusal(.pyro, settings))
        XCTAssertEqual(SettingsLimits.notSentText(.pyro, settings),
                       "Pyro settings not sent: channel 2's trigger is outside what the rocket accepts. "
                           + "Change it in the rocket's settings.")
    }
}
