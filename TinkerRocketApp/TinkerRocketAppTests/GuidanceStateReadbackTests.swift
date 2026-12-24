import XCTest
@testable import TinkerRocketApp

/// GTV Blue, 2026-11-01: the app showed station-keeping ON and the flight
/// computer flew with it OFF.  Every screen showed the profile; the only
/// value the out computer reported ("ge") was its own copy; and sending a
/// guidance config wrote "on" into the app's view of the rocket whether or
/// not the flight computer ever applied it.  The flight computer's own on/off
/// now rides config_guid ("gen"), and the app compares against that alone.
@MainActor
final class GuidanceStateReadbackTests: XCTestCase {

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    private func feed(_ rocket: BLEDevice, _ json: String) {
        rocket.parseTelemetryData(json.data(using: .utf8))
    }

    /// Everything matches RocketProfile's defaults except what a test passes.
    private static func configFrame(ge: Bool) -> String {
        #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":\#(ge),"camt":2,"irate":0}"#
    }
    private static func guidFrame(law: Int = 0, genTail: String) -> String {
        let p = RocketProfile.makeDefault(name: "x")
        return #"{"type":"config_guid","gng":\#(p.pnNavGain),"gma":\#(p.pnMaxAccel),"gaf":\#(p.pnAccelToFin),"gmf":\#(p.pnMaxFinDeg),"gms":\#(p.pnMinSpeed),"gcd":\#(p.pnCoastDelayMs),"gtm":\#(p.pnTargetMode),"gte":\#(p.pnTargetE),"gtn":\#(p.pnTargetN),"gta":\#(p.pnTargetAltM),"gkp":\#(p.pnKpPos),"gkd":\#(p.pnKdVel),"glw":\#(law)\#(genTail)}"#
    }
    private static let identityFrame =
        #"{"type":"config_identity","uid":"boardA","un":"GTV","nid":5,"rid":1,"dt":"R","fw":"test"}"#
    // The other two #915 report frames.
    private static let servoFrame =
        #"{"type":"config_servo","sb2":0,"sb3":0,"sb4":0,"fmn":-60.0,"fmx":60.0,"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0}"#
    private static let rollFrame = #"{"type":"config_roll","n":0,"wp":[]}"#

    private func extras(enabled: Bool?, law: UInt8 = 0) -> RocketGuidanceExtras {
        let p = RocketProfile.makeDefault(name: "x")
        return RocketGuidanceExtras(
            navGain: p.pnNavGain, maxAccel: p.pnMaxAccel,
            accelToFin: p.pnAccelToFin, maxFinDeg: p.pnMaxFinDeg,
            minSpeed: p.pnMinSpeed, coastDelayMs: p.pnCoastDelayMs,
            targetMode: p.pnTargetMode, targetE: p.pnTargetE, targetN: p.pnTargetN,
            targetAltM: p.pnTargetAltM, kpPos: p.pnKpPos, kdVel: p.pnKdVel,
            guidanceLaw: law, enabled: enabled)
    }

    private func profile(guidance: Bool, law: UInt8 = 0) -> RocketProfile {
        var p = RocketProfile.makeDefault(name: "GTV")
        p.guidanceEnabled = guidance
        p.pnGuidanceLaw = law
        return p
    }

    private func config(fc: Bool?, law: UInt8 = 0, ge: Bool = true) -> RocketConfig {
        var c = RocketConfig()
        c.guidanceEnabled = ge
        c.guidanceExtras = extras(enabled: fc, law: law)
        return c
    }

    private func check(_ p: RocketProfile?, _ c: RocketConfig?,
                       connected: Bool = true, baseStation: Bool = false) -> GuidanceStateCheck {
        GuidanceStateCheck.evaluate(profile: p, config: c,
                                    isConnected: connected, isBaseStation: baseStation)
    }

    // MARK: - Parsing

    func testConfigGuid_GenIsTheFlightComputersOnOff() {
        let rocket = makeRocket()
        feed(rocket, Self.guidFrame(genTail: #","gen":false"#))
        XCTAssertEqual(rocket.rocketConfig?.guidanceEnabledOnFlightComputer, false)
        feed(rocket, Self.guidFrame(genTail: #","gen":true"#))
        XCTAssertEqual(rocket.rocketConfig?.guidanceEnabledOnFlightComputer, true)
    }

    func testConfigGuid_WithoutGenIsUnvouched() {
        // Rail off, or an out computer that predates the key.
        let rocket = makeRocket()
        feed(rocket, Self.guidFrame(genTail: ""))
        XCTAssertNotNil(rocket.rocketConfig?.guidanceExtras)
        XCTAssertNil(rocket.rocketConfig?.guidanceEnabledOnFlightComputer)
    }

    func testTheConfigFramesGeIsNotTheFlightComputers() {
        let rocket = makeRocket()
        feed(rocket, Self.configFrame(ge: true))
        XCTAssertEqual(rocket.rocketConfig?.guidanceEnabled, true)
        XCTAssertNil(rocket.rocketConfig?.guidanceEnabledOnFlightComputer)
    }

    // MARK: - Sending is not applying

    func testSendingAGuidanceConfigDoesNotMarkItApplied() {
        let rocket = makeRocket()
        feed(rocket, Self.configFrame(ge: false))
        feed(rocket, Self.guidFrame(genTail: #","gen":false"#))
        var sent: UInt8?
        rocket.commandTap = { cmd, _ in sent = cmd }
        let p = RocketProfile.makeDefault(name: "x")
        rocket.sendGuidanceConfig(enabled: true, navGain: p.pnNavGain, maxAccel: p.pnMaxAccel,
                                  accelToFin: p.pnAccelToFin, maxFinDeg: p.pnMaxFinDeg,
                                  minSpeed: p.pnMinSpeed, coastDelayMs: p.pnCoastDelayMs,
                                  targetMode: p.pnTargetMode, targetE: p.pnTargetE,
                                  targetN: p.pnTargetN, targetAlt: p.pnTargetAltM,
                                  kpPos: p.pnKpPos, kdVel: p.pnKdVel, guidanceLaw: 1,
                                  tiltLimitBoostDeg: p.pnTiltLimitBoostDeg,
                                  tiltLimitCoastDeg: p.pnTiltLimitCoastDeg)
        XCTAssertEqual(sent, 65)
        XCTAssertEqual(rocket.rocketConfig?.guidanceEnabled, false,
                       "a send that never arrived must not read as applied")
        XCTAssertEqual(rocket.rocketConfig?.guidanceEnabledOnFlightComputer, false)
    }

    // MARK: - The check

    func testGtvBlue_ProfileOnRocketOff() {
        let c = check(profile(guidance: true, law: 1), config(fc: false, law: 1))
        XCTAssertEqual(c, .rocketOff)
        XCTAssertTrue(c.isMismatch)
        XCTAssertEqual(c.message, "Guidance is OFF on this board, ON in the rocket's settings")
    }

    func testProfileOffRocketOn() {
        let c = check(profile(guidance: false), config(fc: true))
        XCTAssertEqual(c, .rocketOn)
        XCTAssertTrue(c.isMismatch)
        XCTAssertEqual(c.message, "Guidance is ON on this board, OFF in the rocket's settings")
    }

    func testAgreementSaysNothing() {
        XCTAssertEqual(check(profile(guidance: true, law: 1), config(fc: true, law: 1)), .agrees)
        XCTAssertEqual(check(profile(guidance: false), config(fc: false)), .agrees)
        XCTAssertNil(GuidanceStateCheck.agrees.message)
    }

    func testBothOnDifferentLaws() {
        let c = check(profile(guidance: true, law: 1), config(fc: true, law: 0))
        XCTAssertEqual(c, .lawDiffers(rocket: 0, profile: 1))
        XCTAssertTrue(c.isMismatch)
        XCTAssertEqual(c.message, "Guidance law is PN on this board, station-keep in the rocket's settings")
    }

    func testAGuidanceProfileWithoutTheFlightComputersWordIsUnverified() {
        let p = profile(guidance: true)
        for (c, why) in [
            (check(p, config(fc: true), connected: false), "not connected"),
            (check(p, config(fc: true), baseStation: true), "connect to the board directly to check"),
            (check(p, nil), "the board's settings not read yet"),
            (check(p, RocketConfig()), "flight computer not reporting (power it on)"),
            (check(p, config(fc: nil)), "this board's firmware doesn't report it"),
        ] {
            XCTAssertEqual(c, .unverified(why))
            XCTAssertEqual(c.message, "Guidance unverified \u{2014} \(why)")
            XCTAssertFalse(c.isMismatch)
        }
    }

    func testTheOutComputersGeNeverVouches() {
        // "ge" true with no "gen": the stale-NVS case.  Unverified, not agrees.
        XCTAssertEqual(check(profile(guidance: true), config(fc: nil, ge: true)),
                       .unverified("this board's firmware doesn't report it"))
    }

    func testARollProfileWithNothingToCompareIsQuiet() {
        let p = profile(guidance: false)
        XCTAssertEqual(check(p, nil), .notApplicable)
        XCTAssertEqual(check(p, config(fc: nil)), .notApplicable)
        XCTAssertEqual(check(p, config(fc: true), baseStation: true), .notApplicable)
        XCTAssertNil(GuidanceStateCheck.notApplicable.message)
        XCTAssertEqual(check(nil, config(fc: true)), .notApplicable)
    }

    // MARK: - Adoption

    func testAdoptionTakesOnlyTheFlightComputersOnOff() {
        var p = profile(guidance: false)
        var c = config(fc: nil, ge: true)
        XCTAssertFalse(BoardRig.read(&p, from: c).contains(.guidance))
        XCTAssertFalse(p.guidanceEnabled, "the out computer's copy is not adopted")

        c.guidanceExtras?.enabled = true
        XCTAssertTrue(BoardRig.read(&p, from: c).contains(.guidance))
        XCTAssertTrue(p.guidanceEnabled, "the flight computer's own word wins (#915)")
    }

    // MARK: - Preflight

    func testSettingsStepBlocksOnAMismatch() {
        var ctx = PreflightAutoContext(isConnected: true, hasTelemetry: true)
        ctx.syncState = .synced
        ctx.guidance = .rocketOff
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: ctx),
                       .pending("Guidance is OFF on this board, ON in the rocket's settings"))
        ctx.guidance = .agrees
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: ctx), .satisfied)
        ctx.guidance = .unverified("this board's firmware doesn't report it")
        XCTAssertEqual(PreflightChecklist.autoStatus(.settingsSynced, in: ctx), .satisfied,
                       "older out computers never say; the header carries that line")
    }

    // MARK: - End to end

    /// GTV Blue with the fix: the rocket says station-keep and the board is
    /// owed nothing, the out computer's NVS says "ge":true, the flight
    /// computer holds it off.  The board wins on connect, so the rocket now
    /// shows it off; and when the user turns it back on and that send is lost,
    /// the check says so, and the board stays owed it.
    func testGtvBlue_ConnectThenALostSend() {
        let rig = BoardRig(unitID: "boardA")
        rig.rocket("GTV", own: Set(ConfigGroup.allCases), delivered: true) {
            $0.guidanceEnabled = true; $0.pnGuidanceLaw = 1
        }
        rig.connect(answersWrites: false)
        rig.power(.on)
        rig.feed(Self.configFrame(ge: true))
        rig.report("config_pyro")
        rig.feed(Self.identityFrame)
        XCTAssertEqual(rig.store.activeProfile?.guidanceEnabled, true,
                       "nothing from the flight computer yet: the rocket's is left alone")
        XCTAssertEqual(check(rig.store.activeProfile, rig.device.rocketConfig),
                       .unverified("flight computer not reporting (power it on)"))

        rig.feed(Self.servoFrame)
        rig.feed(Self.guidFrame(law: 1, genTail: #","gen":false"#))
        rig.feed(Self.rollFrame)
        XCTAssertEqual(rig.store.activeProfile?.guidanceEnabled, false, "the flight computer's off is adopted")

        rig.edit { $0.guidanceEnabled = true }   // the user re-enables; the send is lost
        XCTAssertEqual(rig.sent, [.guidance])
        XCTAssertEqual(check(rig.store.activeProfile, rig.device.rocketConfig), .rocketOff)
        rig.disconnect()
        XCTAssertEqual(rig.owed, [.guidance], "sent again at the next connect")
    }
}
