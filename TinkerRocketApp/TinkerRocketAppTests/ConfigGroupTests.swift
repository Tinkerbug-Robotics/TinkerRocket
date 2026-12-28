import XCTest
@testable import TinkerRocketApp

/// The config groups of a rocket's settings (Rocket.swift, ConfigGroupReport.swift)
/// leave no field out: a new setting that is in no group would never reach a
/// board, and one that a comparison misses could differ without a word. Then
/// what a board vouches for, and what moving it to a rocket does.
@MainActor
final class ConfigGroupTests: XCTestCase {

    /// The fields of a settings file that no board is sent.
    private let notSent: Set<String> = [
        "id", "name", "notes", "createdAt", "updatedAt", "ownedGroups",
        "drogueRateFps", "mainRateFps", "mainDeployAltAglFt", "hasDrogue",
    ]

    /// Settings in which every field counts: each pyro channel is a staging one
    /// with delay until on, and there is a waypoint and an antenna offset.
    private func settings() throws -> [String: Any] {
        var p = RocketProfile.makeDefault(name: "R")
        p.setPyroChannels([PyroChannelConfig](repeating: (
            enabled: true, mode: PyroTriggerRule.modeTimeAfterLaunch, value: 5, maxTiltDeg: 20, maxTiltEverDeg: 60,
            minHeightM: 15, minClimbMps: 15, untilOn: true, untilTiltDeg: 10, untilMaxDelayS: 10), count: 4))
        p.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 10)]
        p.imuOrientSetting = 8
        p.antennaOffset = AntennaOffset(known: true, xMm: 1, yMm: 2, zMm: 3)
        return try XCTUnwrap(JSONSerialization.jsonObject(with: JSONEncoder().encode(p)) as? [String: Any])
    }

    private func profile(_ json: [String: Any]) throws -> RocketProfile {
        try JSONDecoder().decode(RocketProfile.self, from: JSONSerialization.data(withJSONObject: json))
    }

    /// Another value of the same kind.
    private func other(_ value: Any) throws -> Any {
        switch value {
        case let n as NSNumber where CFGetTypeID(n) == CFBooleanGetTypeID():
            return !n.boolValue
        case let n as NSNumber:
            return n.doubleValue + 1
        case var waypoints as [[String: Any]]:
            waypoints[0]["angleDeg"] = 20
            return waypoints
        case let servos as [Int] where Set(servos).count == 4:   // each in its own slot
            return Array(servos.reversed())
        case let list as [Any]:
            return try [other(list[0])] + list.dropFirst()
        default:
            return try XCTUnwrap(nil as Any?, "no other value for \(value)")
        }
    }

    private func payload(_ group: ConfigGroup, _ p: RocketProfile) -> Data? {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        var sent: Data?
        device.commandTap = { command, payload in sent = Data([command]) + payload }
        ActiveRocketSyncer.send(group, profile: p, to: device)
        return sent
    }

    func testEveryFieldIsInOneGroupThatComparesCopiesAndSendsIt() throws {
        let json = try settings()
        let before = try profile(json)
        for field in Set(json.keys).subtracting(notSent).sorted() {
            var changed = json
            changed[field] = try other(XCTUnwrap(json[field]))
            let after = try profile(changed)

            let groups = ConfigGroup.changed(from: before, to: after)
            guard groups.count == 1, let group = groups.first else {
                XCTFail("\(field) is in \(groups.count) groups")
                continue
            }
            XCTAssertEqual(ConfigGroup.allCases.filter { !$0.sameOnWire(before, after) }, [group],
                           "\(field), at the precision it is reported in")
            var copy = before
            group.copy(from: after, into: &copy)
            XCTAssertTrue(group.same(copy, after), "\(field) is copied")
            XCTAssertNotNil(payload(group, before))
            XCTAssertNotEqual(payload(group, before), payload(group, after), "\(field) is sent")
        }
    }

    /// What the walk above goes by. A field left out of it would be lost at the
    /// next start of the app, too. It is there under the name it is stored by:
    /// that every field has one is testEveryStoredProfilePropertyHasAStoredKey.
    func testEveryFieldIsInTheSettingsFile() throws {
        XCTAssertEqual(try settings().keys.sorted(), RocketProfile.CodingKeys.allCases.map(\.stringValue).sorted())
    }

    /// A number changed by less than the board reports is the user's edit all
    /// the same, and is no change when it comes back.
    func testADifferenceNoReportCanShowIsAnEditAndNotAReading() throws {
        let json = try settings()
        let before = try profile(json)
        var walked = 0
        for case let (field?, value as Float) in Mirror(reflecting: before).children {
            var changed = json
            changed[field] = Double(value.nextUp)
            let after = try profile(changed)
            XCTAssertEqual(ConfigGroup.changed(from: before, to: after).count, 1, field)
            XCTAssertEqual(ConfigGroup.allCases.filter { !$0.sameOnWire(before, after) }, [], field)
            walked += 1
        }
        XCTAssertGreaterThan(walked, 30)
    }

    /// A rocket takes a 0 in these limits for "not given", and reports what it
    /// goes by: the tilt when it fires, 15 m, 15 m/s, and delay until off. That
    /// value only: any other is another setting. And only in a channel that is
    /// off: one that is on is not sent with a 0.
    func testALimitOfZeroIsTheOneTheRocketGoesByInstead() {
        typealias Change = (inout PyroChannelConfig) -> Void
        let limits: [(name: String, zero: Change, reported: Change, other: Change)] = [
            ("tilt since launch", { $0.maxTiltEverDeg = 0 }, { $0.maxTiltEverDeg = 20 }, { $0.maxTiltEverDeg = 21 }),
            ("min height", { $0.minHeightM = 0 }, { $0.minHeightM = 15 }, { $0.minHeightM = 16 }),
            ("min climb", { $0.minClimbMps = 0 }, { $0.minClimbMps = 15 }, { $0.minClimbMps = 16 }),
            ("delay until", { $0.untilTiltDeg = 0 }, { $0.untilOn = false; $0.untilMaxDelayS = 0 }, { _ in }),
        ]
        func settings(_ change: Change) -> RocketProfile {
            var channel: PyroChannelConfig = (
                enabled: false, mode: PyroTriggerRule.modeTimeAfterBurnout, value: 5, maxTiltDeg: 20,
                maxTiltEverDeg: 60, minHeightM: 40, minClimbMps: 30, untilOn: true, untilTiltDeg: 10,
                untilMaxDelayS: 12)
            change(&channel)
            var p = RocketProfile.makeDefault(name: "R")
            p.setPyroChannels([channel] + ActiveRocketSyncer.pyroChannels(p).dropFirst())
            return p
        }
        for limit in limits {
            let zero = settings(limit.zero)
            for (other, same) in [(limit.reported, true), (limit.other, false)] {
                XCTAssertEqual(ConfigGroup.pyro.sameOnWire(zero, settings(other)), same, limit.name)
                XCTAssertEqual(ConfigGroup.pyro.sameOnWire(settings(other), zero), same, limit.name)
            }
            XCTAssertFalse(ConfigGroup.pyro.same(zero, settings(limit.reported)), "\(limit.name): an edit all the same")
            var on = [zero, settings(limit.reported)]
            for i in on.indices { on[i].pyro1Enabled = true }
            XCTAssertFalse(ConfigGroup.pyro.sameOnWire(on[0], on[1]), "\(limit.name), the channel on")
        }
        // One so small that the rocket reports it as 0.0 is the one that was set.
        let small: [(name: String, set: Change, reported: Change)] = [
            ("min height", { $0.minHeightM = 0.03 }, { $0.minHeightM = 0 }),
            ("min climb", { $0.minClimbMps = 0.04 }, { $0.minClimbMps = 0 }),
            ("min height below 0", { $0.minHeightM = -0.03 }, { $0.minHeightM = 0 }),
            ("min climb below 0", { $0.minClimbMps = -0.04 }, { $0.minClimbMps = 0 }),
        ]
        for limit in small {
            let set = settings(limit.set), reported = settings(limit.reported)
            XCTAssertTrue(ConfigGroup.pyro.sameOnWire(set, reported), "\(limit.name), so small")
            XCTAssertTrue(ConfigGroup.pyro.sameOnWire(reported, set), "\(limit.name), so small")
            XCTAssertFalse(ConfigGroup.pyro.same(set, reported), "\(limit.name), so small: an edit all the same")
        }
    }

    func testABeetleHasFiveOfTheGroups() {
        XCTAssertEqual(ConfigGroup.ordered(ConfigGroup.applying(to: .beetle)),
                       [.imuOrient, .imuRate, .gnssLog, .battery, .pyro])
        XCTAssertEqual(ConfigGroup.applying(to: .mantis), Set(ConfigGroup.allCases))
        XCTAssertEqual(ConfigGroup.applying(to: nil), Set(ConfigGroup.allCases))
    }

    // MARK: - What a board says

    private typealias Report = (type: String, changes: [String: Any?])

    /// A board that has sent these reports, its flight computer's answer among
    /// them or not.
    private func board(_ reports: [Report]) -> BLEDevice {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        for report in reports { device.receive(report: report.type, report.changes) }
        return device
    }

    /// The rest of a group stays as the settings have it: what the app holds
    /// for it is its own default, which nobody chose.
    func testWhatABoardDoesNotReportStaysAsItIs() throws {
        var own = RocketProfile.makeDefault(name: "R")
        own.servoBias1 = 10
        own.servoHz = 50
        own.servoBias2 = 20
        own.finTravelDeg = 90
        own.pidKp = 0.9
        own.rollDelayMs = 500
        own.rateCapDps = 120
        own.kpAngle = 5
        own.flightStabilizationEnabled = true
        own.pnNavGain = 9
        own.pnTiltLimitBoostDeg = 10
        func read(_ group: ConfigGroup, _ reports: [Report]) -> RocketProfile? {
            let device = board(reports)
            return device.rocketConfig?.reported(group, over: own, link: device.settingsLink)
        }
        let main: Report = ("config", [:]), pyro: Report = ("config_pyro", [:]), servo: Report = ("config_servo", [:])

        let ofServo = try XCTUnwrap(read(.servo, [pyro, servo]))
        XCTAssertEqual([ofServo.servoBias1, ofServo.servoBias2], [10, 0], "the main report has the first trim")
        XCTAssertEqual(ofServo.servoHz, 50)
        XCTAssertEqual(ofServo.finTravelDeg, 120)
        let ofMain = try XCTUnwrap(read(.servo, [main]))
        XCTAssertEqual([ofMain.servoBias1, ofMain.servoBias2], [0, 20])
        XCTAssertEqual(ofMain.finTravelDeg, 90)

        let roll = try XCTUnwrap(read(.rollControl, [("config", ["rcap": 0, "kpang": 0, "iwind": -1])]))
        XCTAssertEqual(roll.rollDelayMs, 0)
        XCTAssertEqual([roll.rateCapDps, roll.kpAngle], [120, 5], "the board flies its own defaults")

        let flightStabilization = try XCTUnwrap(read(.flightStabilization, [main, ("config_guid", ["gen": nil])]))
        XCTAssertEqual(flightStabilization.pnNavGain, 5)
        XCTAssertTrue(flightStabilization.flightStabilizationEnabled)
        XCTAssertEqual(flightStabilization.pnTiltLimitBoostDeg, 10)

        for (group, reports) in [(ConfigGroup.servo, [pyro]), (.pid, [pyro, servo]), (.rollControl, [pyro, servo]),
                                 (.pyro, [main, servo]), (.finLayout, [main]), (.flightStabilization, [main]),
                                 (.rollProfile, [main]), (.imuOrient, [main])] {
            XCTAssertNil(read(group, reports), "\(group)")
        }
    }

    /// The main report comes again after a change, and what the other reports
    /// said stays. A field left out there would be the app's default from then
    /// on, and be taken for the board's.
    func testAnotherMainReportKeepsWhatTheOthersSaid() throws {
        let ofTheMainReport: Set<String> = [
            "servoBias1", "servoHz", "servoMinUs", "servoMaxUs", "pidKp", "pidKi", "pidKd", "pidMinCmd", "pidMaxCmd",
            "servoEnabled", "gainScheduleEnabled", "servoEnabledFromFlightComputer", "gainScheduleFromFlightComputer",
            "useAngleControl", "rollDelayMs", "rollMinSpeedMps", "rateCapDps", "kpAngle", "integralSepThreshold",
            "rollGainsReported", "flightStabilizationEnabled", "imuRateHz", "imuRateMaxHz", "gnssLogSetting",
            "antennaOffset", "antennaOffsetFromFlightComputer", "loraFreqMHz", "loraSF", "loraBwKHz", "loraCR", "loraTxPower",
            "loraHopDisabled", "loraHopDwell", "loraTxDisabled", "loraTxSlots",
        ]
        func fields(_ device: BLEDevice) throws -> [String: String] {
            let config = try XCTUnwrap(device.rocketConfig)
            return Dictionary(uniqueKeysWithValues: Mirror(reflecting: config).children
                .map { ($0.label ?? "", "\($0.value)") })
        }
        var channels: [String: Any?] = ["camt": 1], limits: [String: Any?] = [:]
        for n in 1...4 {
            channels.merge(["p\(n)e": true, "p\(n)m": 2, "p\(n)v": 7, "p\(n)t": 25]) { $1 }
            limits.merge(["p\(n)te": 50, "p\(n)h": 40, "p\(n)c": 35, "p\(n)ut": 12, "p\(n)um": 9]) { $1 }
        }
        let main = board([("config", [:])])
        let device = board([("config", [:]), ("config_pyro", channels), ("config_pyro_lim", limits),
                            ("imu_orient", ["set": 8]), ("config_servo", [:]), ("config_guid", [:]),
                            ("config_tilt", [:]), ("config_roll", [:])])
        device.receive(#"{"type":"config_region","lrg":1,"lrs":1,"lro":2,"lrf":1,"lrl":14,"lra":false,"lhp":10,"# +
                       #""lhpa":true,"lrd":10,"lru":500,"lrr":1,"lrp":true,"lrh":3,"lrk":918.2,"bty":-1}"#)
        let said = try fields(device), mainSaid = try fields(main)
        XCTAssertEqual(Set(said.keys.filter { said[$0] != mainSaid[$0] }), Set(said.keys).subtracting(ofTheMainReport))

        device.receive(report: "config")
        XCTAssertEqual(try fields(device), said)
    }

    /// Whether a board that has sent these reports vouches for `group`.
    private func vouches(_ group: ConfigGroup, _ reports: [Report]) -> Bool {
        let device = board(reports)
        return device.rocketConfig?.vouches(for: group, link: device.settingsLink) ?? false
    }

    func testWhatABoardMustReportToVouchForAGroup() {
        let main: Report = ("config", [:]), pyro: Report = ("config_pyro", [:]), servo: Report = ("config_servo", [:])
        let enough: [(ConfigGroup, [Report])] = [
            (.servo, [main, servo]), (.pid, [main]), (.servoEnable, [main]), (.gainSchedule, [main]),
            (.rollControl, [main]), (.rollProfile, [("config_roll", [:])]), (.flightStabilization, [("config_guid", [:])]),
            (.finLayout, [servo]), (.camera, [pyro]), (.imuOrient, [main, ("imu_orient", [:])]), (.imuRate, [main]),
            (.gnssLog, [main]), (.antennaOffset, [main]), (.pyro, [pyro]),
            (.battery, [("config_region", ["bty": 1])]), (.battery, [("config_region", ["bty": -1]), main]),
            (.pyro, [("config_pyro", ["p1m": 2]), ("config_pyro_lim", [:])]),
            (.pyro, [("config_pyro", ["src": nil, "fnv": nil, "p4e": true])]),   // firmware that names no source
        ]
        for (group, reports) in enough { XCTAssertTrue(vouches(group, reports), "\(group) \(reports)") }

        let notEnough: [(ConfigGroup, [Report])] = [
            // Another report made the readback: it holds the app's defaults.
            (.servo, [pyro, servo]), (.pid, [pyro, servo]), (.rollControl, [pyro, servo]),
            (.servo, [main]),   // half of it
            (.servoEnable, [("config", ["sensrc": "oc"])]), (.servoEnable, [("config", ["sensrc": nil])]),
            (.gainSchedule, [("config", ["gssrc": "oc"])]), (.gainSchedule, [("config", ["gssrc": nil])]),
            (.rollControl, [("config", ["rcap": 0, "kpang": 0, "iwind": -1])]),   // "firmware default"
            (.rollProfile, [main]),
            (.flightStabilization, [main]), (.flightStabilization, [main, ("config_guid", ["gen": nil])]),
            (.finLayout, [main]), (.finLayout, [("config_servo", ["faz": [0, 0, 180, 270]])]),
            (.camera, [main]), (.camera, [("config_pyro", ["camsrc": "oc"])]), (.camera, [("config_pyro", ["camsrc": nil])]),
            (.imuOrient, [main]), (.imuOrient, [main, ("imu_orient", ["set": nil])]),
            (.imuRate, [("config", ["irate": nil])]),
            (.gnssLog, [("config", ["glog": nil])]), (.gnssLog, [("config", ["glog": 7])]),
            (.antennaOffset, [("config", ["antsrc": "oc"])]), (.antennaOffset, [("config", ["antsrc": nil])]),
            (.antennaOffset, [("config", ["antk": nil])]),
            (.battery, [main]), (.battery, [("config_region", ["bty": nil])]), (.battery, [("config_region", ["bty": 7])]),
            (.pyro, [("config_pyro", ["src": "oc", "fnv": nil, "p1e": true])]),
            (.pyro, [("config_pyro", ["fnv": false, "p1e": true])]), (.pyro, [("config_pyro", ["fnv": nil, "p1e": true])]),
            (.pyro, [("config_pyro", ["src": nil, "fnv": nil])]),
            // A channel that fires on the way up, and its limits are to follow.
            (.pyro, [("config_pyro", ["p1m": 2])]), (.pyro, [("config_pyro", ["p4m": 3])]),
            (.pyro, [("config_pyro", ["p1m": 2]), ("config_pyro_lim", ["src": "oc"])]),
        ]
        for (group, reports) in notEnough { XCTAssertFalse(vouches(group, reports), "\(group) \(reports)") }
        for list in [enough, notEnough] { XCTAssertEqual(Set(list.map(\.0)), Set(ConfigGroup.allCases)) }

        // Firmware from before the limits were reported never sends them.
        let device = board([("config_pyro", ["p1m": 2])])
        device.settingsLink.limitsWaitUsedUp = true
        XCTAssertEqual(device.rocketConfig?.vouches(for: .pyro, link: device.settingsLink), true)
    }

    // MARK: - What a move does

    func testAMoveSendsWhatTheRocketOwnsAndReadsTheRest() {
        let all = Set(ConfigGroup.allCases)
        for family in [BoardFamily.mantis, nil] {
            let move = BoardMove(owned: [.pid, .imuRate, .pyro], family: family)
            XCTAssertEqual(move.sends, [.pid, .imuRate, .pyro])
            XCTAssertEqual(move.reads, all.subtracting([.pid, .imuRate, .pyro]))
            XCTAssertEqual(BoardMove(owned: [], family: family).reads, all)
            XCTAssertEqual(BoardMove(owned: all, family: family).reads, [])
        }
        let beetle = BoardMove(owned: [.pid, .imuRate, .pyro], family: .beetle)
        XCTAssertEqual(beetle.sends, [.imuRate, .pyro])
        XCTAssertEqual(beetle.reads, [.imuOrient, .gnssLog, .battery])
        XCTAssertEqual(BoardMove(owned: [.pid], family: .beetle).sends, [], "nothing of it applies")
    }
}
