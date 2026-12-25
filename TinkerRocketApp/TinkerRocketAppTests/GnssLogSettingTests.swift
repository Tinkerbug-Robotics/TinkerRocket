import XCTest
@testable import TinkerRocketApp

/// The GNSS log setting (cmd 79): with a Septentrio mosaic-G5, either all of
/// its data in the log and the IMU at most 4k ("Detailed", the default), or
/// its position and once-a-second raw measurements with the 8k rates open
/// ("Reduced"). The out computer reports the setting as the config frame's
/// "glog" and moves "irmax" with it, which the rate menu already follows.
@MainActor
final class GnssLogSettingTests: XCTestCase {

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    private func feed(_ rocket: BLEDevice, _ json: String) {
        rocket.parseTelemetryData(json.data(using: .utf8))
    }

    func testTheValuesMatchTheFirmware() {
        // RocketComputerTypes.h: GNSS_LOG_DETAILED 0, GNSS_LOG_REDUCED 1.
        XCTAssertEqual(RocketProfile.gnssLogDetailed, 0)
        XCTAssertEqual(RocketProfile.gnssLogReduced, 1)
        XCTAssertEqual(RocketProfile.makeDefault(name: "x").gnssLogSetting, RocketProfile.gnssLogDetailed)
    }

    func testGlogIsParsed() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","irate":1,"irmax":7680,"glog":1}"#)
        XCTAssertEqual(rocket.rocketConfig?.gnssLogSetting, RocketProfile.gnssLogReduced)
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840,"glog":0}"#)
        XCTAssertEqual(rocket.rocketConfig?.gnssLogSetting, RocketProfile.gnssLogDetailed)
    }

    func testOlderFirmwareAndUnknownValuesReadAsNotReported() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840}"#)
        XCTAssertNotNil(rocket.rocketConfig)
        XCTAssertNil(rocket.rocketConfig?.gnssLogSetting)
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840,"glog":7}"#)
        XCTAssertNil(rocket.rocketConfig?.gnssLogSetting)
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840,"glog":-1}"#)
        XCTAssertNil(rocket.rocketConfig?.gnssLogSetting)
    }

    func testTheReducedLogOpensTheEightKRates() {
        // What the OC sends after cmd 79 with a mosaic-G5: the readback again,
        // with the board's own limit, and the kept 8k setting flying again.
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840,"glog":0}"#)
        feed(rocket, #"{"type":"config","irate":1,"irmax":7680,"glog":1}"#)
        XCTAssertEqual(rocket.rocketConfig?.imuRateMaxHz, 7680)
        XCTAssertEqual(rocket.rocketConfig?.imuRateHz, RocketProfile.imuRateDynamic8k)
        let shown = RocketProfile.imuRateChoices.filter { $0.peakHz <= 7680 }
        XCTAssertEqual(shown.map(\.label), ["4k Dynamic", "8k Dynamic", "1k", "2k", "4k", "8k"])
    }

    func testTheProfileKeepsIt() throws {
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.gnssLogSetting = RocketProfile.gnssLogReduced
        let data = try JSONEncoder().encode(p)
        let back = try JSONDecoder().decode(RocketProfile.self, from: data)
        XCTAssertEqual(back.gnssLogSetting, RocketProfile.gnssLogReduced)
    }

    func testAProfileFromBeforeTheSettingIsDetailed() throws {
        let legacy = #"{"name":"Old","imuRateHz":0}"#.data(using: .utf8)!
        XCTAssertEqual(try JSONDecoder().decode(RocketProfile.self, from: legacy).gnssLogSetting,
                       RocketProfile.gnssLogDetailed)
        let corrupt = #"{"name":"Odd","gnssLogSetting":9}"#.data(using: .utf8)!
        XCTAssertEqual(try JSONDecoder().decode(RocketProfile.self, from: corrupt).gnssLogSetting,
                       RocketProfile.gnssLogDetailed)
    }

    func testTheRocketsSettingIsAdopted() {
        var p = RocketProfile.makeDefault(name: "Goblin")
        var cfg = RocketConfig()
        cfg.gnssLogSetting = RocketProfile.gnssLogReduced
        XCTAssertTrue(BoardRig.read(&p, from: cfg).contains(.gnssLog))
        XCTAssertEqual(p.gnssLogSetting, RocketProfile.gnssLogReduced)
    }

    func testARocketThatDoesNotReportItLeavesTheSettingAlone() {
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.gnssLogSetting = RocketProfile.gnssLogReduced
        XCTAssertFalse(BoardRig.read(&p, from: RocketConfig()).contains(.gnssLog))
        XCTAssertEqual(p.gnssLogSetting, RocketProfile.gnssLogReduced)
    }

    func testSendingItIsCommand79WithOneByte() {
        let rocket = makeRocket()
        var sent: [(UInt8, Data)] = []
        rocket.commandTap = { sent.append(($0, $1)) }
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840,"glog":0}"#)
        rocket.sendGnssLogConfig(RocketProfile.gnssLogReduced)
        XCTAssertEqual(sent.count, 1)
        XCTAssertEqual(sent.first?.0, 79)
        XCTAssertEqual(sent.first?.1, Data([1]))
        // The cached readback follows at once, like the other config senders.
        XCTAssertEqual(rocket.rocketConfig?.gnssLogSetting, RocketProfile.gnssLogReduced)
    }

    /// Firmware without the setting ignores the command. The picker stays
    /// locked, and its footer goes on asking for an update.
    func testSendingItUnlocksNothingOnFirmwareWithoutIt() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840}"#)
        rocket.sendGnssLogConfig(RocketProfile.gnssLogReduced)
        XCTAssertNil(rocket.rocketConfig?.gnssLogSetting)
    }

    // MARK: - The caption (user 2026-11-30: the selected setting's IMU limit first, then the two modes)

    func testTheCaptionLeadsWithTheSelectedSettingsLimit() {
        let modes = GnssLogCopy.modes
        let detailed = RocketProfile.gnssLogDetailed, reduced = RocketProfile.gnssLogReduced
        for receiver in ["mosaic-G5", "PX1105R"] {
            XCTAssertEqual(GnssLogCopy.caption(receiver: receiver, setting: detailed, reaches8k: true),
                           "Detailed GNSS logging limits IMU logging rate to 4k. " + modes, receiver)
            XCTAssertEqual(GnssLogCopy.caption(receiver: receiver, setting: reduced, reaches8k: true),
                           "Reduced GNSS logging allows IMU logging rate up to 8k. " + modes, receiver)
            // A board whose own top is 4k: Reduced unlocks nothing to name.
            XCTAssertEqual(GnssLogCopy.caption(receiver: receiver, setting: reduced, reaches8k: false), modes, receiver)
        }
        for setting in [detailed, reduced] {
            XCTAssertEqual(GnssLogCopy.caption(receiver: "gnss-sdr-dev", setting: setting, reaches8k: false),
                           "This receiver limits IMU logging rate to 4k. " + modes + " It logs the same either way.")
            XCTAssertEqual(GnssLogCopy.caption(receiver: "u-blox", setting: setting, reaches8k: true),
                           modes + " This receiver logs the same either way.")
            XCTAssertEqual(GnssLogCopy.caption(receiver: nil, setting: setting, reaches8k: false),
                           modes + " With a mosaic-G5 or PX100, Detailed limits IMU logging rate to 4k.")
            XCTAssertEqual(GnssLogCopy.caption(receiver: "", setting: setting, reaches8k: false),
                           GnssLogCopy.caption(receiver: nil, setting: setting, reaches8k: false))
        }
    }

    func testTheSectionIsHiddenForAUblox() {
        XCTAssertFalse(GnssLogCopy.showsSection(receiver: "u-blox"))
        for receiver in ["mosaic-G5", "PX1105R", "gnss-sdr-dev", "LC86G", ""] {
            XCTAssertTrue(GnssLogCopy.showsSection(receiver: receiver), receiver)
        }
        XCTAssertTrue(GnssLogCopy.showsSection(receiver: nil), "unknown (not connected): shown")
    }
}
