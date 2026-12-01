import XCTest
@testable import TinkerRocketApp

/// #1708: roll control ("sen") and the gain schedule ("gs") are adopted into
/// the profile only when they are the flight computer's own ("sensrc" /
/// "gssrc":"fc"). The out computer's copy is the last cmd 14 / cmd 22 it
/// relayed, which the flight computer may never have taken; adopting it let a
/// connect write that into the profile while the flight computer flew
/// something else, and let rail-off and rail-on connects flip the profile.
final class RollReadbackProvenanceTests: XCTestCase {

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    private static func configFrame(sen: Bool, gs: Bool, tail: String) -> String {
        #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":\#(sen),"gs":\#(gs)\#(tail),"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":false,"camt":1,"irate":0}"#
    }

    // MARK: - Parsing

    func testTheSourcesAreParsed() throws {
        let rocket = makeRocket()
        rocket.parseTelemetryData(Self.configFrame(sen: false, gs: true,
                                                   tail: #","sensrc":"fc","gssrc":"oc""#).data(using: .utf8))
        let cfg = try XCTUnwrap(rocket.rocketConfig)
        XCTAssertFalse(cfg.servoEnabled)
        XCTAssertTrue(cfg.servoEnabledFromFlightComputer)
        XCTAssertTrue(cfg.gainScheduleEnabled)
        XCTAssertFalse(cfg.gainScheduleFromFlightComputer)
    }

    func testAnOutComputerThatPredatesTheKeysIsItsOwnCopy() throws {
        let rocket = makeRocket()
        rocket.parseTelemetryData(Self.configFrame(sen: false, gs: false, tail: "").data(using: .utf8))
        let cfg = try XCTUnwrap(rocket.rocketConfig)
        XCTAssertFalse(cfg.servoEnabledFromFlightComputer)
        XCTAssertFalse(cfg.gainScheduleFromFlightComputer)
    }

    func testAFrameWithoutTheKeysClearsAnEarlierFlightComputerSource() throws {
        let rocket = makeRocket()
        rocket.parseTelemetryData(Self.configFrame(sen: true, gs: true,
                                                   tail: #","sensrc":"fc","gssrc":"fc""#).data(using: .utf8))
        rocket.parseTelemetryData(Self.configFrame(sen: false, gs: false,
                                                   tail: #","sensrc":"oc","gssrc":"oc""#).data(using: .utf8))
        let cfg = try XCTUnwrap(rocket.rocketConfig)
        XCTAssertFalse(cfg.servoEnabledFromFlightComputer)
        XCTAssertFalse(cfg.gainScheduleFromFlightComputer)
    }

    func testWhatTheAppSentIsNotTheFlightComputers() throws {
        let rocket = makeRocket()
        rocket.parseTelemetryData(Self.configFrame(sen: true, gs: true,
                                                   tail: #","sensrc":"fc","gssrc":"fc""#).data(using: .utf8))
        rocket.sendServoControlConfig(enabled: false)
        rocket.sendGainScheduleConfig(enabled: false)
        let cfg = try XCTUnwrap(rocket.rocketConfig)
        XCTAssertFalse(cfg.servoEnabled)
        XCTAssertFalse(cfg.servoEnabledFromFlightComputer)
        XCTAssertFalse(cfg.gainScheduleEnabled)
        XCTAssertFalse(cfg.gainScheduleFromFlightComputer)
    }

    // MARK: - Adoption

    func testOnlyTheFlightComputersCopyIsAdopted() {
        var cfg = RocketConfig()
        cfg.servoEnabled = false
        cfg.gainScheduleEnabled = false

        var p = RocketProfile.makeDefault(name: "x")
        p.servoControlEnabled = true
        p.gainScheduleEnabled = true
        var changed = ActiveRocketSyncer.adopt(&p, from: cfg)
        XCTAssertFalse(changed.contains(ActiveRocketSyncer.groupServoControl),
                       "the out computer's copy is not the rocket's roll control")
        XCTAssertFalse(changed.contains(ActiveRocketSyncer.groupGainSchedule))
        XCTAssertTrue(p.servoControlEnabled)
        XCTAssertTrue(p.gainScheduleEnabled)

        cfg.servoEnabledFromFlightComputer = true
        cfg.gainScheduleFromFlightComputer = true
        changed = ActiveRocketSyncer.adopt(&p, from: cfg)
        XCTAssertTrue(changed.contains(ActiveRocketSyncer.groupServoControl))
        XCTAssertTrue(changed.contains(ActiveRocketSyncer.groupGainSchedule))
        XCTAssertFalse(p.servoControlEnabled, "the flight computer's own setting wins")
        XCTAssertFalse(p.gainScheduleEnabled)
    }

    func testEachSettingFollowsItsOwnSource() {
        var cfg = RocketConfig()
        cfg.servoEnabled = false
        cfg.gainScheduleEnabled = false
        cfg.servoEnabledFromFlightComputer = true
        var p = RocketProfile.makeDefault(name: "x")
        p.servoControlEnabled = true
        p.gainScheduleEnabled = true
        let changed = ActiveRocketSyncer.adopt(&p, from: cfg)
        XCTAssertTrue(changed.contains(ActiveRocketSyncer.groupServoControl))
        XCTAssertFalse(changed.contains(ActiveRocketSyncer.groupGainSchedule))
        XCTAssertFalse(p.servoControlEnabled)
        XCTAssertTrue(p.gainScheduleEnabled)
    }
}
