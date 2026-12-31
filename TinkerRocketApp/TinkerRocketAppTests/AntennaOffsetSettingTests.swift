import XCTest
@testable import TinkerRocketApp

/// The GNSS antenna offset (cmd 81): from the flight computer's IMU to the
/// GNSS antenna, in millimeters along the board's own axes, or Unknown (the
/// default). Sent as `[known u8][x_mm i16][y_mm i16][z_mm i16]`; the out
/// computer reports it as the config frame's "antk"/"antx"/"anty"/"antz",
/// all four absent on firmware without the setting.
@MainActor
final class AntennaOffsetSettingTests: XCTestCase {

    private func makeRocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        return d
    }

    private func feed(_ rocket: BLEDevice, _ json: String) {
        rocket.parseTelemetryData(json.data(using: .utf8))
    }

    private func measured(_ x: Int16, _ y: Int16, _ z: Int16) -> AntennaOffset {
        AntennaOffset(known: true, xMm: x, yMm: y, zMm: z)
    }

    // MARK: Defaults

    func testANewProfileIsUnknown() {
        let p = RocketProfile.makeDefault(name: "x")
        XCTAssertFalse(p.antennaOffsetKnown)
        XCTAssertEqual(p.antennaXMm, 0)
        XCTAssertEqual(p.antennaYMm, 0)
        XCTAssertEqual(p.antennaZMm, 0)
        XCTAssertEqual(p.antennaOffset, AntennaOffset.unknown)
    }

    func testUnknownAlwaysStoresZeros() {
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.antennaOffset = measured(312, -25, 4)
        XCTAssertTrue(p.antennaOffsetKnown)
        p.antennaOffset = AntennaOffset(known: false, xMm: 7, yMm: 8, zMm: 9)
        XCTAssertFalse(p.antennaOffsetKnown)
        XCTAssertEqual(p.antennaXMm, 0)
        XCTAssertEqual(p.antennaYMm, 0)
        XCTAssertEqual(p.antennaZMm, 0)
    }

    // MARK: The command

    func testSendingItIsCommand80WithSevenLittleEndianBytes() {
        let rocket = makeRocket()
        var sent: [(UInt8, Data)] = []
        rocket.commandTap = { sent.append(($0, $1)) }
        feed(rocket, #"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0}"#)
        rocket.sendAntennaOffsetConfig(measured(312, -25, 4))
        XCTAssertEqual(sent.count, 1)
        XCTAssertEqual(sent.first?.0, 81)
        // 312 = 0x0138, -25 = 0xFFE7, 4 = 0x0004.
        let expected = Data([0x01, 0x38, 0x01, 0xE7, 0xFF, 0x04, 0x00])
        XCTAssertEqual(sent.first?.1, expected)
        // The cached readback follows at once, like the other config senders.
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, measured(312, -25, 4))
    }

    func testTheLimitsEncode() {
        let low = measured(-2000, 2000, 0).payload
        XCTAssertEqual(low, Data([0x01, 0x30, 0xF8, 0xD0, 0x07, 0x00, 0x00]))
    }

    func testUnknownGoesOutAsZeros() {
        let rocket = makeRocket()
        var sent: [(UInt8, Data)] = []
        rocket.commandTap = { sent.append(($0, $1)) }
        rocket.sendAntennaOffsetConfig(.unknown)
        XCTAssertEqual(sent.first?.0, 81)
        XCTAssertEqual(sent.first?.1, Data([0, 0, 0, 0, 0, 0, 0]))
    }

    func testAnOffsetTheFirmwareWouldRefuseIsNeverSent() {
        let rocket = makeRocket()
        var sent: [(UInt8, Data)] = []
        rocket.commandTap = { sent.append(($0, $1)) }
        rocket.sendAntennaOffsetConfig(measured(2001, 0, 0))
        rocket.sendAntennaOffsetConfig(measured(0, -2001, 0))
        XCTAssertTrue(sent.isEmpty)
    }

    func testSendingToFirmwareWithoutItDoesNotPretendItHasIt() {
        let rocket = makeRocket()
        rocket.commandTap = { _, _ in }
        feed(rocket, #"{"type":"config","irate":0}"#)
        rocket.sendAntennaOffsetConfig(measured(10, 20, 30))
        XCTAssertNotNil(rocket.rocketConfig)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
    }

    // MARK: Typed fields

    func testTypedMillimeters() {
        XCTAssertEqual(AntennaOffset.parseMm("312"), 312)
        XCTAssertEqual(AntennaOffset.parseMm("-25"), -25)
        XCTAssertEqual(AntennaOffset.parseMm(" 4 "), 4)
        XCTAssertEqual(AntennaOffset.parseMm("2000"), 2000)
        XCTAssertEqual(AntennaOffset.parseMm("-2000"), -2000)
        XCTAssertNil(AntennaOffset.parseMm("2001"))
        XCTAssertNil(AntennaOffset.parseMm("-2001"))
        XCTAssertNil(AntennaOffset.parseMm("12.5"))
        XCTAssertNil(AntennaOffset.parseMm(""))
        XCTAssertNil(AntennaOffset.parseMm("abc"))
        XCTAssertNil(AntennaOffset.parseMm("99999999999999999999"))
    }

    // MARK: The readback

    func testTheReadbackIsParsed() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","antk":1,"antx":312,"anty":-25,"antz":4}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, measured(312, -25, 4))
        feed(rocket, #"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, AntennaOffset.unknown)
    }

    func testOlderFirmwareReadsAsNotReported() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","irate":0,"irmax":3840,"glog":0}"#)
        XCTAssertNotNil(rocket.rocketConfig)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
    }

    func testAMissingKeyReadsAsNotReported() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","antk":1,"antx":312,"anty":-25}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
        feed(rocket, #"{"type":"config","antx":312,"anty":-25,"antz":4}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
    }

    func testValuesTheFirmwareWouldRefuseReadAsNotReported() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","antk":2,"antx":0,"anty":0,"antz":0}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
        feed(rocket, #"{"type":"config","antk":-1,"antx":0,"anty":0,"antz":0}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
        feed(rocket, #"{"type":"config","antk":1,"antx":2001,"anty":0,"antz":0}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
        feed(rocket, #"{"type":"config","antk":1,"antx":0,"anty":0,"antz":-2001}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
        feed(rocket, #"{"type":"config","antk":1,"antx":"12","anty":0,"antz":0}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
        feed(rocket, #"{"type":"config","antk":1,"antx":1.5,"anty":0,"antz":0}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
    }

    func testTheLimitsLand() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","antk":1,"antx":-2000,"anty":2000,"antz":0}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, measured(-2000, 2000, 0))
    }

    func testAnUnknownReportCarriesZeros() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","antk":0,"antx":5,"anty":6,"antz":7}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, AntennaOffset.unknown)
    }

    /// "antsrc": "fc" when the four keys are the flight computer's own
    /// report, "oc" when they are the out computer's copy of the last cmd 81
    /// it relayed (the rail off, or a flight computer too old to report it).
    /// Only "fc" counts; absent is an out computer that predates the key,
    /// which can only hold its copy.
    func testTheReadbackSaysWhoseOffsetItIs() {
        let rocket = makeRocket()
        feed(rocket, #"{"type":"config","antk":1,"antx":312,"anty":-25,"antz":4,"antsrc":"fc"}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, measured(312, -25, 4))
        XCTAssertEqual(rocket.rocketConfig?.antennaOffsetFromFlightComputer, true)

        feed(rocket, #"{"type":"config","antk":1,"antx":312,"anty":-25,"antz":4,"antsrc":"oc"}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, measured(312, -25, 4))
        XCTAssertEqual(rocket.rocketConfig?.antennaOffsetFromFlightComputer, false)

        // A fresh readback says it again: the source never carries over.
        feed(rocket, #"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"fc"}"#)
        feed(rocket, #"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, AntennaOffset.unknown)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffsetFromFlightComputer, false)

        feed(rocket, #"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"FC"}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffsetFromFlightComputer, false)
        feed(rocket, #"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":1}"#)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffsetFromFlightComputer, false)
        // No offset, nothing to vouch for.
        feed(rocket, #"{"type":"config","antsrc":"fc"}"#)
        XCTAssertNil(rocket.rocketConfig?.antennaOffset)
        XCTAssertEqual(rocket.rocketConfig?.antennaOffsetFromFlightComputer, false)
    }

    /// The cached readback follows a send at once, but as what was sent, not
    /// as the flight computer's report: the screen says so until the next
    /// readback does.
    func testASentOffsetIsNotTheFlightComputersReportYet() {
        let rocket = makeRocket()
        rocket.commandTap = { _, _ in }
        feed(rocket, #"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"fc"}"#)
        rocket.sendAntennaOffsetConfig(measured(312, -25, 4))
        XCTAssertEqual(rocket.rocketConfig?.antennaOffset, measured(312, -25, 4))
        XCTAssertEqual(rocket.rocketConfig?.antennaOffsetFromFlightComputer, false)
    }

    // MARK: The profile

    func testTheProfileKeepsIt() throws {
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.antennaOffset = measured(312, -25, 4)
        let data = try JSONEncoder().encode(p)
        let back = try JSONDecoder().decode(RocketProfile.self, from: data)
        XCTAssertEqual(back.antennaOffset, measured(312, -25, 4))
        XCTAssertEqual(back.antennaXMm, 312)
        XCTAssertEqual(back.antennaYMm, -25)
        XCTAssertEqual(back.antennaZMm, 4)
    }

    func testTheExportCarriesIt() throws {
        // #297: the config export is the encoded profile.
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.antennaOffset = measured(312, -25, 4)
        let data = try JSONEncoder().encode(p)
        let json = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        XCTAssertEqual(json["antennaOffsetKnown"] as? Bool, true)
        XCTAssertEqual(json["antennaXMm"] as? Int, 312)
        XCTAssertEqual(json["antennaYMm"] as? Int, -25)
        XCTAssertEqual(json["antennaZMm"] as? Int, 4)
    }

    func testAProfileFromBeforeTheSettingIsUnknown() throws {
        let legacy = #"{"name":"Old","imuRateHz":0}"#.data(using: .utf8)!
        let p = try JSONDecoder().decode(RocketProfile.self, from: legacy)
        XCTAssertEqual(p.antennaOffset, AntennaOffset.unknown)
    }

    func testACorruptStoredOffsetIsUnknownAndKeepsTheProfile() throws {
        let cases = [
            #"{"name":"Odd","antennaOffsetKnown":true,"antennaXMm":5000,"antennaYMm":0,"antennaZMm":0}"#,
            #"{"name":"Odd","antennaOffsetKnown":true,"antennaXMm":99999,"antennaYMm":0,"antennaZMm":0}"#,
            #"{"name":"Odd","antennaOffsetKnown":true,"antennaXMm":1,"antennaYMm":2}"#,
            #"{"name":"Odd","antennaOffsetKnown":"yes","antennaXMm":1,"antennaYMm":2,"antennaZMm":3}"#,
            #"{"name":"Odd","antennaOffsetKnown":false,"antennaXMm":1,"antennaYMm":2,"antennaZMm":3}"#,
        ]
        for text in cases {
            let p = try JSONDecoder().decode(RocketProfile.self, from: text.data(using: .utf8)!)
            XCTAssertEqual(p.name, "Odd")
            XCTAssertEqual(p.antennaOffset, AntennaOffset.unknown, text)
            XCTAssertEqual(p.antennaXMm, 0, text)
        }
    }

    // MARK: The syncer

    /// A readback carrying `offset` as the flight computer's own report.
    private func fcReport(_ offset: AntennaOffset) -> RocketConfig {
        var cfg = RocketConfig()
        cfg.antennaOffset = offset
        cfg.antennaOffsetFromFlightComputer = true
        return cfg
    }

    func testTheRocketsOffsetIsAdopted() {
        var p = RocketProfile.makeDefault(name: "Goblin")
        XCTAssertEqual(BoardRig.read(&p, from: fcReport(measured(312, -25, 4))), [.antennaOffset])
        XCTAssertEqual(p.antennaOffset, measured(312, -25, 4))
    }

    func testTheRocketsUnknownIsAdopted() {
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.antennaOffset = measured(312, -25, 4)
        XCTAssertEqual(BoardRig.read(&p, from: fcReport(.unknown)), [.antennaOffset])
        XCTAssertEqual(p.antennaOffset, AntennaOffset.unknown)
    }

    func testAMatchingOffsetIsNotAChange() {
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.antennaOffset = measured(312, -25, 4)
        XCTAssertEqual(BoardRig.read(&p, from: fcReport(measured(312, -25, 4))), [])
    }

    /// Only the flight computer's own report ("antsrc":"fc"). The out
    /// computer's copy of the last cmd 81 it relayed — the rail off, or a
    /// flight computer too old to report it — is not adopted, whatever it
    /// holds.
    func testTheOutComputersCopyIsNotAdopted() {
        for copy in [AntennaOffset.unknown, measured(10, 20, 30)] {
            var p = RocketProfile.makeDefault(name: "Goblin")
            p.antennaOffset = measured(312, -25, 4)
            var cfg = RocketConfig()
            cfg.antennaOffset = copy
            cfg.antennaOffsetFromFlightComputer = false
            XCTAssertFalse(BoardRig.read(&p, from: cfg).contains(.antennaOffset), "\(copy)")
            XCTAssertEqual(p.antennaOffset, measured(312, -25, 4), "\(copy)")
        }
    }

    /// The same through the readback parser: what "oc" or no "antsrc" brings
    /// in is left out of the settings, what "fc" brings in is taken.
    func testOnlyAnFcReadbackIsAdopted() throws {
        for (frame, adopted) in [
            (#"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"oc"}"#, false),
            (#"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0}"#, false),
            (#"{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"fc"}"#, true),
        ] {
            let rocket = makeRocket()
            feed(rocket, frame)
            var p = RocketProfile.makeDefault(name: "Goblin")
            p.antennaOffset = measured(312, -25, 4)
            let cfg = try XCTUnwrap(rocket.rocketConfig)
            XCTAssertEqual(BoardRig.read(&p, from: cfg).contains(.antennaOffset), adopted, frame)
            XCTAssertEqual(p.antennaOffset, adopted ? .unknown : measured(312, -25, 4), frame)
        }
    }

    func testARocketThatDoesNotReportItLeavesTheOffsetAlone() {
        var p = RocketProfile.makeDefault(name: "Goblin")
        p.antennaOffset = measured(312, -25, 4)
        XCTAssertFalse(BoardRig.read(&p, from: RocketConfig()).contains(.antennaOffset))
        XCTAssertEqual(p.antennaOffset, measured(312, -25, 4))
    }

    // MARK: The syncer, end to end

    private static func offset(_ x: Int, _ y: Int, _ z: Int) -> [String: Any?] {
        ["antk": 1, "antx": x, "anty": y, "antz": z]
    }

    /// A board that is owed nothing, in a rocket that owns `offset`, connected
    /// with the rail off: only the out computer's copy is on offer, `copy` or
    /// (10, 20, 30).
    private func connectRailOff(rocket offset: AntennaOffset, copy: [String: Any?]? = nil) -> BoardRig {
        let rig = BoardRig(unitID: "boardA")
        rig.rocket("Atlas", own: Set(ConfigGroup.allCases), delivered: true) { $0.antennaOffset = offset }
        rig.connect()
        rig.power(.off)
        rig.report("config", (copy ?? Self.offset(10, 20, 30))
            .merging(["antsrc": "oc", "sensrc": "oc", "gssrc": "oc"]) { own, _ in own })
        rig.report("config_pyro", ["src": "oc", "fnv": nil, "camsrc": "oc"])
        rig.identify()
        return rig
    }

    /// The rail comes up: the flight computer boots and reports, the out
    /// computer sends the readback again.
    private func railOn(_ rig: BoardRig, _ offset: [String: Any?]) {
        rig.power(.on)
        rig.report("config", offset)
        rig.report("config_pyro")
    }

    /// Connected with the rail off: only the out computer's copy is on offer,
    /// so the rocket keeps its own; when the flight computer's report lands
    /// its offset is adopted, and said so — like the camera's.
    func testRailOffAtConnect_TheFlightComputersOffsetIsAdoptedWhenItArrives() {
        let rig = connectRailOff(rocket: measured(312, -25, 4))
        XCTAssertEqual(rig.device.rocketConfig?.antennaOffset, measured(10, 20, 30))
        XCTAssertEqual(rig.settings.antennaOffset, measured(312, -25, 4))
        XCTAssertEqual(rig.syncer.readGroups, [])

        railOn(rig, Self.offset(100, 0, -50))

        XCTAssertEqual(rig.settings.antennaOffset, measured(100, 0, -50),
                       "the flight computer's own offset is the rocket's")
        XCTAssertEqual(rig.syncer.readGroups, [.antennaOffset])
        XCTAssertEqual(rig.syncer.syncState, .synced)
        XCTAssertEqual(rig.sent, [])
    }

    /// The same, with the flight computer agreeing with the rocket: nothing to say.
    func testRailOffAtConnect_AFlightComputerThatAgreesIsNoAdoption() {
        let rig = connectRailOff(rocket: measured(312, -25, 4))
        XCTAssertEqual(rig.syncer.syncState, .waitingForPower([]), "not checked yet")

        railOn(rig, Self.offset(312, -25, 4))

        XCTAssertEqual(rig.device.rocketConfig?.antennaOffsetFromFlightComputer, true)
        XCTAssertEqual(rig.settings.antennaOffset, measured(312, -25, 4))
        XCTAssertEqual(rig.syncer.readGroups, [])
        XCTAssertEqual(rig.syncer.syncState, .synced)
    }

    /// The board is put in another rocket before its flight computer reports:
    /// it is owed that rocket's offset, so what it reports is read into
    /// neither rocket. (While each rocket had its own settings per board, this
    /// was a switch of the active one, which sent the offset at once. It now
    /// waits for the flight computer, which cannot take it with the rail off.)
    func testRailOffAtConnect_AMoveToAnotherRocketStandsAgainstTheLateReport() throws {
        let rig = connectRailOff(rocket: measured(312, -25, 4))
        let first = try XCTUnwrap(rig.store.activeId)

        rig.rocket("Backup", own: [.antennaOffset])
        XCTAssertEqual(rig.syncer.syncState, .waitingForPower([.antennaOffset]))
        railOn(rig, Self.offset(100, 0, -50))

        XCTAssertEqual(rig.settings.name, "Backup")
        XCTAssertEqual(rig.settings.antennaOffset, AntennaOffset.unknown)
        XCTAssertEqual(rig.store.settings(of: first)?.antennaOffset, measured(312, -25, 4))
        XCTAssertFalse(rig.syncer.readGroups.contains(.antennaOffset))
        XCTAssertEqual(rig.payloads(of: 81), [AntennaOffset.unknown.payload])
    }

    /// The user sets the offset while the rail is off: it is owed to the
    /// board, and the flight computer's boot report still carries its old
    /// value as its own. That report is not the board disagreeing with the
    /// phone: the user's value stands, nothing is said, and it is sent. (It
    /// used to be sent at once, to wait in the out computer; now the app waits
    /// for the flight computer.)
    func testRailOffAtConnect_AnOffsetTheUserSetSinceIsNotOverwrittenByTheLateReport() {
        let rig = connectRailOff(rocket: measured(312, -25, 4))

        rig.edit { $0.antennaOffset = self.measured(50, 60, 70) }
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.syncer.syncState, .waitingForPower([.antennaOffset]))

        railOn(rig, Self.offset(10, 20, 30))

        XCTAssertEqual(rig.payloads(of: 81), [measured(50, 60, 70).payload])
        XCTAssertEqual(rig.settings.antennaOffset, measured(50, 60, 70), "the user's offset stands")
        XCTAssertEqual(rig.syncer.readGroups, [])
        rig.takeWrites()
        XCTAssertEqual(rig.syncer.syncState, .synced)

        // A readback the out computer had queued before it relayed the cmd 81
        // is not adopted either.
        rig.report("config", Self.offset(10, 20, 30))
        XCTAssertEqual(rig.settings.antennaOffset, measured(50, 60, 70))
        XCTAssertEqual(rig.syncer.readGroups, [])
        XCTAssertEqual(rig.payloads(of: 81).count, 1)
    }

    /// Send All with the rail off: the rocket's offset is unchanged, but
    /// sending it is the user's act. The flight computer's boot report (its
    /// old value, as "fc") is not adopted over it.
    func testRailOffAtConnect_SendAllStandsAgainstTheLateReport() {
        let rig = connectRailOff(rocket: measured(312, -25, 4))

        rig.syncer.sendAllSettings()
        settleMainQueue()
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.syncer.syncState, .waitingForPower(ConfigGroup.allCases))

        railOn(rig, Self.offset(10, 20, 30))

        XCTAssertEqual(rig.sent, ConfigGroup.allCases)
        XCTAssertEqual(rig.payloads(of: 81), [measured(312, -25, 4).payload])
        XCTAssertEqual(rig.settings.antennaOffset, measured(312, -25, 4), "the rocket's offset stands")
        XCTAssertEqual(rig.syncer.readGroups, [])
    }

    /// The user changes the offset and sets it back before the flight
    /// computer reports: the rocket holds the same offset again, but both
    /// were the user's acts. The boot report's old value is not adopted over
    /// them. (Each was sent at once before; now what they leave is.)
    func testRailOffAtConnect_AnOffsetChangedAndSetBackIsNotOverwrittenByTheLateReport() {
        let rig = connectRailOff(rocket: measured(312, -25, 4))
        for offset in [measured(50, 60, 70), measured(312, -25, 4)] {
            rig.edit { $0.antennaOffset = offset }
        }

        railOn(rig, Self.offset(10, 20, 30))

        XCTAssertEqual(rig.payloads(of: 81), [measured(312, -25, 4).payload])
        XCTAssertEqual(rig.settings.antennaOffset, measured(312, -25, 4), "the user's offset stands")
        XCTAssertEqual(rig.syncer.readGroups, [])
    }

    /// The three #915 config-report frames the out computer relays after the
    /// config frame, each one a copy of the current readback plus its group.
    private func feedConfigReport(_ rig: BoardRig, servoBias2: Int) {
        rig.report("config_servo", ["sb2": servoBias2])
        rig.report("config_guid")
        rig.report("config_roll")
    }

    /// The same user edit, with the report groups also missing at connect
    /// (the out computer's normal boot state). They carry the readback in hand
    /// along, the antenna in it, when they land after the rail comes up. They
    /// are adopted; the user's offset stands.
    func testRailOffAtConnect_TheReportGroupsDoNotOverwriteAnOffsetTheUserSetSince() {
        let rig = connectRailOff(rocket: measured(312, -25, 4))
        XCTAssertNil(rig.device.rocketConfig?.servoExtras, "no report groups at connect")
        XCTAssertEqual(rig.settings.servoBias2, 0)

        rig.edit { $0.antennaOffset = self.measured(50, 60, 70) }
        rig.power(.on)
        rig.report("config", Self.offset(10, 20, 30))
        feedConfigReport(rig, servoBias2: 40)
        rig.report("config_pyro")

        XCTAssertEqual(rig.settings.servoBias2, 40, "the report groups are adopted")
        XCTAssertEqual(rig.settings.antennaOffset, measured(50, 60, 70), "the user's offset stands")
        XCTAssertEqual(rig.syncer.readGroups, [.servo])
        XCTAssertEqual(rig.payloads(of: 81), [measured(50, 60, 70).payload])
    }

    /// What was said to be adopted stands when a later report adds to it.
    func testRailOffAtConnect_TheReportGroupsAddToWhatWasAdopted() {
        let rig = connectRailOff(rocket: measured(312, -25, 4))
        railOn(rig, Self.offset(100, 0, -50))
        XCTAssertEqual(rig.syncer.readGroups, [.antennaOffset])

        feedConfigReport(rig, servoBias2: 40)

        XCTAssertEqual(rig.settings.servoBias2, 40)
        XCTAssertEqual(rig.settings.antennaOffset, measured(100, 0, -50))
        XCTAssertEqual(rig.syncer.readGroups, [.servo, .antennaOffset])
    }

    /// The connect-time readback lacks the setting (a lost frame): the rocket
    /// keeps its own. The flight computer's own offset is adopted when it does
    /// come. (It used to be left out for good then: only a report the app had
    /// seen coming was trusted. What the board is owed now says what its
    /// reports may change, whenever they arrive.)
    func testAReadbackThatLackedTheOffsetIsAdoptedFromWhenItCarriesIt() {
        let missing: [String: Any?] = ["antk": nil, "antx": nil, "anty": nil, "antz": nil]
        let rig = connectRailOff(rocket: measured(312, -25, 4), copy: missing)
        XCTAssertNil(rig.device.rocketConfig?.antennaOffset)
        railOn(rig, missing)
        XCTAssertEqual(rig.settings.antennaOffset, measured(312, -25, 4))
        XCTAssertEqual(rig.syncer.readGroups, [])

        rig.report("config", Self.offset(10, 20, 30))

        XCTAssertEqual(rig.settings.antennaOffset, measured(10, 20, 30))
        XCTAssertEqual(rig.syncer.readGroups, [.antennaOffset])
    }
}
