import XCTest
@testable import TinkerRocketApp

/// The battery type (#2157), against the case table the firmware and the
/// Android suite run too (BatteryTypeTest.kt), and the setting's way to a board
/// and back.
@MainActor
final class BatteryTypeTests: XCTestCase {

    /// tests_cpp/fixtures/app_behavior/battery_types.json, located as
    /// SettingsAccessTests finds its fixture.
    private static let fixtureURL: URL = {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/battery_types.json")
    }()

    private func cases(_ block: String, atLeast count: Int) throws -> [[String: Any]] {
        let data = try Data(contentsOf: Self.fixtureURL)
        let table = try XCTUnwrap(try JSONSerialization.jsonObject(with: data) as? [String: Any])
        let cases = try XCTUnwrap(table[block] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, count, "the fixture lost its cases")
        return cases
    }

    private func float(_ any: Any?) -> Float? { (any as? NSNumber)?.floatValue }

    private func code(_ c: [String: Any]) throws -> BatteryCode {
        try XCTUnwrap(BatteryCode(rawValue: try XCTUnwrap(c["code"] as? Int)))
    }

    private func family(_ c: [String: Any]) -> BoardFamily? {
        ["beetle": .beetle, "mantis": .mantis][c["board"] as? String ?? ""]
    }

    /// A telemetry frame with this case's battery in it, as the board sends it.
    private func telemetry(_ c: [String: Any]) throws -> TelemetryData {
        let health = ["OK": 1, "DEGRADED": 2, "BAD": 3][c["state"] as? String ?? ""] ?? 0
        var frame: [String: Any] = ["st": c["rocket"] as? String ?? "READY",
                                    "fs": c["fc_off"] as? Bool == true ? 0 : 16, "h": health << 10]
        if let volts = c["volts"] as? NSNumber { frame["vol"] = volts }
        if c["slept"] as? Bool == true { frame["slp"] = 1 }
        let code = try code(c)
        if code == .percent { frame["soc"] = 50 } else { frame["btp"] = code.rawValue }
        return try JSONDecoder().decode(TelemetryData.self, from: JSONSerialization.data(withJSONObject: frame))
    }

    // MARK: - The shared table

    func testTypes_matchTheSharedFixture() throws {
        let cases = try cases("types", atLeast: 2)
        XCTAssertEqual(cases.count, BatteryType.allCases.count)
        for c in cases {
            let type = try XCTUnwrap(BatteryType(rawValue: UInt8(try XCTUnwrap(c["type"] as? Int))))
            XCTAssertEqual(type.name, c["name"] as? String)
            XCTAssertEqual(type.readyVolts, float(c["ready"]), type.name)
            XCTAssertEqual(type.minVolts, float(c["min"]), type.name)
            XCTAssertEqual(type.checkTypeVolts, float(c["check_type"]), type.name)
        }
    }

    func testCharge_matchesTheSharedFixture() throws {
        for c in try cases("charge", atLeast: 20) {
            let t = try telemetry(c), expect = c["charge"] as? String
            XCTAssertEqual(BatteryText.charge(code: try code(c), volts: t.voltage, health: t.battHealth), expect, "\(c)")
            if t.batteryCode != .percent { XCTAssertEqual(t.socDisplay, expect ?? "—", "\(c)") }
        }
    }

    /// With the flight computer off the app judges by the voltage, as the board
    /// does in the C++ test of the same cases.
    func testJudged_isWhatTheBoardWouldSay() throws {
        for c in try cases("states", atLeast: 20) {
            let expect: BatteryText.Health = try XCTUnwrap(
                ["OK": .ok, "DEGRADED": .degraded, "BAD": .bad, "NA": .na][try XCTUnwrap(c["state"] as? String)])
            XCTAssertEqual(BatteryText.judged(code: try code(c), volts: float(c["volts"])), expect, "\(c)")
        }
    }

    func testNotes_matchTheSharedFixture() throws {
        for c in try cases("notes", atLeast: 20) {
            XCTAssertEqual(try telemetry(c).batteryAdvisoryText(family: family(c)), c["text"] as? String, "\(c)")
        }
    }

    func testSettingTexts_matchTheSharedFixture() throws {
        for c in try cases("settings", atLeast: 6) {
            let type = try XCTUnwrap(BatteryType(rawValue: UInt8(try XCTUnwrap(c["type"] as? Int))))
            XCTAssertEqual(BatteryText.settingFooter(type, code: try code(c), family: family(c)),
                           c["text"] as? String, "\(c)")
        }
    }

    func testUpdate_matchesTheSharedFixture() throws {
        for c in try cases("update", atLeast: 10) {
            let soc = float(c["soc"]), volts = float(c["volts"]), code = try code(c)
            let refusal = RocketUpdatePlan.startRefusal(isConnected: true, isBaseStation: false, hasTelemetry: true,
                                                        state: "READY", pyroArmed: false,
                                                        soc: soc, battery: code, volts: volts)
            XCTAssertEqual(refusal?.message(soc: soc, battery: code, volts: volts), c["refusal"] as? String, "\(c)")
        }
    }

    // MARK: - Telemetry

    /// A base station from before the setting relays the charge field as it is.
    func testAnOlderBaseStationsChargeIsTheTypeAndNoPercentage() throws {
        for (soc, code) in [("-100.0", BatteryCode.lifepo4), ("-101.0", .lifepo4Unfit), ("-25.0", .percent), ("0.0", .percent)] {
            let t = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"soc":\#(soc),"vol":6.6}"#.utf8))
            XCTAssertEqual(t.batteryCode, code, soc)
            XCTAssertEqual(t.soc == nil, code != .percent, soc)
        }
        let future = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"btp":9,"vol":6.6}"#.utf8))
        XCTAssertEqual(future.batteryCode, .percent)
        XCTAssertEqual(future.socDisplay, "—", "a type this app does not know has no charge to show")
        XCTAssertTrue(future.chargeUnknown)
    }

    /// The verdict names the battery type where that is what is wrong.
    func testReadiness_ATooHighPackIsNotReadyAndSaysToCheckTheType() throws {
        func verdict(volts: Double, battery: Int, gnss: Int = 1) throws -> TelemetryData.FlightReadiness {
            // Baro, IMU, EKF and magnetometer OK; the GNSS from bit 8, the battery from bit 10.
            let health = 0b01010101 | gnss << 8 | battery << 10
            return try JSONDecoder().decode(TelemetryData.self, from: Data(
                #"{"st":"READY","btp":1,"vol":\#(volts),"h":\#(health)}"#.utf8)).flightReadiness
        }
        XCTAssertEqual(try verdict(volts: 6.6, battery: 1), .ready)
        XCTAssertEqual(try verdict(volts: 6.45, battery: 2), .caution)
        XCTAssertEqual(try verdict(volts: 8.2, battery: 2), .checkBatteryType)
        XCTAssertEqual(try verdict(volts: 8.2, battery: 2, gnss: 2), .checkBatteryType)
        XCTAssertEqual(try verdict(volts: 6.6, battery: 1, gnss: 2), .caution)
        XCTAssertEqual(try verdict(volts: 6.2, battery: 3), .notReady)
        XCTAssertEqual(TelemetryData.FlightReadiness.checkBatteryType.label, "Not ready: check battery type")
    }

    // MARK: - The readback and the command

    private func region(_ device: BLEDevice, _ bty: Any?) { device.receive(report: "config_region", ["bty": bty]) }

    func testReadback() {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.receive(report: "config")
        XCTAssertNil(device.rocketConfig?.batteryType, "firmware without the setting")
        region(device, 1)
        XCTAssertEqual(device.rocketConfig?.batteryType, 1)
        XCTAssertEqual(device.rocketConfig?.batteryTypeNeverSet, false)
        device.receive(report: "config")
        XCTAssertEqual(device.rocketConfig?.batteryType, 1, "it rides config_region, which follows")
        region(device, -1)
        XCTAssertEqual(device.rocketConfig?.batteryType, 0, "nobody has set it: judged as a LiPo")
        XCTAssertEqual(device.rocketConfig?.batteryTypeNeverSet, true)
        for unknown in [2, 7, 300] {
            region(device, unknown)
            XCTAssertNil(device.rocketConfig?.batteryType, "\(unknown)")
        }
        region(device, nil)
        XCTAssertNil(device.rocketConfig?.batteryType)
    }

    func testTheCommandIsOneByte() {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        var written: [(UInt8, Data)] = []
        device.commandTap = { written.append(($0, $1)) }
        device.isConnected = true
        device.receive(report: "config")
        device.sendBatteryType(BatteryType.lifepo4.rawValue)
        XCTAssertNil(device.rocketConfig?.batteryType, "firmware without the setting ignores it")
        region(device, -1)
        device.sendBatteryType(BatteryType.lifepo4.rawValue)
        XCTAssertEqual(written.map(\.0), [88, 88])
        XCTAssertEqual(written.map(\.1), [Data([1]), Data([1])])
        XCTAssertEqual(device.rocketConfig?.batteryType, 1)
        XCTAssertEqual(device.rocketConfig?.batteryTypeNeverSet, false)
    }

    // MARK: - Stored with the rocket

    func testTheRocketsFileKeepsIt() throws {
        XCTAssertEqual(RocketProfile.makeDefault(name: "x").batteryType, BatteryType.lipo.rawValue)
        var p = RocketProfile.makeDefault(name: "x")
        p.batteryType = BatteryType.lifepo4.rawValue
        XCTAssertEqual(try JSONDecoder().decode(RocketProfile.self, from: JSONEncoder().encode(p)).batteryType, 1)
        for file in [#"{"name":"Old"}"#, #"{"name":"Odd","batteryType":9}"#] {
            XCTAssertEqual(try JSONDecoder().decode(RocketProfile.self, from: Data(file.utf8)).batteryType, 0, file)
        }
    }

    // MARK: - The settings sync

    private func connect(_ rig: BoardRig, bty: Any?) {
        rig.connect()
        rig.power(.on)
        rig.report("config")
        rig.report("config_region", ["bty": bty])
        rig.report("config_pyro")
        rig.report("config_identity", ["uid": rig.unitID, "fw": "f204e64-m2+20261201-1000"])
        rig.report("imu_orient")
    }

    func testARocketTakesTheTypeSetOnItsFirstBoard() {
        let rig = BoardRig()
        rig.rocket()
        connect(rig, bty: 1)
        XCTAssertTrue(rig.owned.contains(.battery))
        XCTAssertEqual(rig.settings.batteryType, 1)
        XCTAssertEqual(rig.sent, [])
    }

    /// Nobody has set it on the board: its LiPo is a default, and a rocket with
    /// a type of its own keeps that and sends it.
    func testABoardNobodySetIsSentTheRocketsType() {
        let rig = BoardRig()
        rig.rocket(delivered: true) { $0.batteryType = 1 }
        connect(rig, bty: -1)
        XCTAssertEqual(rig.settings.batteryType, 1)
        XCTAssertEqual(rig.sent, [.battery])
        XCTAssertEqual(rig.payloads(of: 88), [Data([1])])
        rig.answerAndTakeWrites()
        XCTAssertEqual(rig.owed, [])
        // The readback from before the write, once more.
        rig.report("config_region", ["bty": -1])
        rig.pass(5)
        XCTAssertEqual(rig.sent, [.battery], "once")
        XCTAssertEqual(rig.syncer.syncState, .synced)

        rig.disconnect()
        connect(rig, bty: 1)
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.syncer.syncState, .synced)
    }

    /// Set to LiPo on the board, on another phone: that is a change.
    func testATypeSetOnTheBoardIsTaken() {
        let rig = BoardRig()
        rig.rocket(delivered: true) { $0.batteryType = 1 }
        connect(rig, bty: 0)
        XCTAssertEqual(rig.settings.batteryType, 0)
        XCTAssertEqual(rig.sent, [])
    }

    /// Old firmware is sent it and ignores it; updated, it is sent it again.
    func testFirmwareThatLearnsTheSettingIsSentItAgain() {
        let rig = BoardRig()
        rig.rocket { $0.batteryType = 1 }
        connect(rig, bty: nil)
        XCTAssertEqual(rig.sent, [.battery])
        rig.answerAndTakeWrites()
        XCTAssertEqual(rig.store.tooOldFor(rig.unitID), [.battery])
        rig.disconnect()

        connect(rig, bty: nil)
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.settings.batteryType, 1)
        rig.disconnect()

        connect(rig, bty: -1)
        XCTAssertEqual(rig.sent, [.battery])
        XCTAssertEqual(rig.settings.batteryType, 1)
    }

    /// The type is the out computer's: a new flight computer beside it says
    /// nothing of it, so the board is not taken out of its rocket for it.
    func testAnErasedFlightComputerIsNotToldByTheBatteryType() {
        let rig = BoardRig()
        rig.rocket(delivered: true) { $0.batteryType = 1 }
        rig.connect()
        rig.power(.on)
        rig.report("config")
        rig.report("config_region", ["bty": 0])
        rig.report("config_pyro", ["fnv": false])
        rig.report("config_identity", ["uid": rig.unitID, "fw": "f204e64-m2+20261201-1000"])
        XCTAssertNotNil(rig.store.rocketOfBoard(rig.unitID))
    }

    // MARK: - The flight log

    /// soc_raw -1 and -2: no percentage, and so an empty field in the CSV.
    func testALoggedLiFePO4PackHasNoCharge() throws {
        func soc(_ raw: Int16) throws -> Double {
            var record = Data(count: 8)   // time, volts, amps
            withUnsafeBytes(of: raw.littleEndian) { record.append(contentsOf: $0) }
            return SensorConverter().convertPOWER(try POWERData(from: record)).soc
        }
        XCTAssertEqual(try soc(-1), -100)
        XCTAssertEqual(try soc(-2), -101)
        XCTAssertEqual(BatteryCode.ofSoc(Float(try soc(-1))), .lifepo4)
        XCTAssertEqual(BatteryCode.ofSoc(Float(try soc(-2))), .lifepo4Unfit)
        XCTAssertEqual(try soc(0), -25)
        XCTAssertEqual(try soc(.max), 125)
    }
}
