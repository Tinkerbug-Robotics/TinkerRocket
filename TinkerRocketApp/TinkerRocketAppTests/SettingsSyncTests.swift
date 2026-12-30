import Combine
import XCTest
@testable import TinkerRocketApp

/// What the settings sync does that the shared cases (RocketSettingsCasesTests)
/// do not play: staging channels, whose limits come back in a report of their
/// own; a pyro report that does not come; a board of unknown family; an edit
/// cut short; a phone that is full; the out computer's word for every group; a
/// rocket taken away before the hardware ID was known; a write that fails and a
/// value that can't be sent; a flight computer that was erased; calibrations;
/// the active rocket; two flight computers; and what each state says. When a
/// write counts as the board's is in SettingsTakenTests.
@MainActor
final class SettingsSyncTests: XCTestCase {

    private var rig: BoardRig!
    private var unit: String { rig.unitID }
    private var state: ActiveRocketSyncer.SyncState { rig.syncer.syncState }
    private let all = Set(ConfigGroup.allCases)

    override func setUp() async throws { rig = BoardRig() }
    override func tearDown() async throws { rig = nil }

    /// Connects with the flight computer running and the board known. The test
    /// plays the answers to writes (`rig.answer`).
    private func connect() {
        rig.connect(answersWrites: false)
        rig.power(.on)
        rig.identify()
    }

    /// Reports that arrive together: the app runs after the last one.
    private func reportTogether(_ reports: (type: String, changes: [String: Any?])...) {
        for r in reports { rig.device.receive(report: r.type, r.changes) }
        settleMainQueue()
    }

    /// The reports of an out computer whose flight computer is off: what names
    /// its source names the out computer.
    private let outComputersCopies: [String: [String: Any?]] = [
        "config": ["sensrc": "oc", "gssrc": "oc", "antsrc": "oc"],
        "config_pyro": ["src": "oc", "fnv": nil, "camsrc": "oc"],
    ]

    // MARK: - Staging channels

    /// Channel 1 as a staging channel, the rest off. `src` "oc": the out
    /// computer's copy of it.
    private func staging(_ value: Float = 5, src: String = "fc") -> [String: Any?] {
        ["p1e": true, "p1m": 2, "p1v": value, "p1t": 20, "src": src, "fnv": src == "fc" ? true : nil]
    }

    private func limits(_ height: Float, src: String? = "fc") -> [String: Any?] { ["p1h": height, "src": src] }

    /// A rocket that owns a staging channel 1 with this min height, and the
    /// board in it.
    @discardableResult
    private func rocketWithStagingChannel(height: Float, delivered: Bool = false) -> UUID {
        rig.rocket(own: [.pyro], delivered: delivered) { p in
            p.pyro1Enabled = true
            p.pyro1TriggerMode = PyroTriggerRule.modeTimeAfterLaunch
            p.pyro1TriggerValue = 5
            p.pyro1MaxTiltDeg = 20
            p.pyro1MaxTiltEverDeg = 60
            p.pyro1AscentMinHeightM = height
            p.pyro1AscentMinClimbMps = 15
        }
    }

    func testAStagingChannelIsConfirmedOnlyByLimitsThatCameAfterTheWrite() {
        rocketWithStagingChannel(height: 30)
        connect()
        // Another value on the board, and by chance the right limits.
        reportTogether(("config_pyro", staging(4)), ("config_pyro_lim", limits(30)))
        XCTAssertEqual(rig.sent, [.pyro])
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .confirmingPyro)

        rig.report("config_pyro", staging())
        XCTAssertEqual(rig.owed, [.pyro], "the limits in hand are from before the write")
        XCTAssertEqual(state, .confirmingPyro)
        rig.report("config_pyro_lim", limits(15))
        XCTAssertEqual(rig.owed, [.pyro], "not the rocket's limits")
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 30)
        rig.report("config_pyro_lim", limits(30))
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.sent, [.pyro])
    }

    /// A report in hand can be older than a write still on its way, so what the
    /// board seems to hold is written all the same. Reports that come before
    /// the flight computer had time to take that say nothing of it either.
    func testAStagingChannelTheBoardAlreadyReportsIsWrittenAndConfirmedAnew() {
        rocketWithStagingChannel(height: 30)
        connect()
        reportTogether(("config_pyro", staging()), ("config_pyro_lim", limits(30)))
        XCTAssertEqual(rig.sent, [.pyro])
        rig.answer()
        reportTogether(("config_pyro", staging()), ("config_pyro_lim", limits(30)))
        XCTAssertEqual(state, .confirmingPyro)
        rig.takeWrites()
        XCTAssertEqual(state, .confirmingPyro, "both reports are from before that")
        rig.report("config_pyro", staging())
        XCTAssertEqual(state, .confirmingPyro, "the limits still are")
        rig.report("config_pyro_lim", limits(30))
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.sent, [.pyro])
    }

    /// Firmware from before the limits were reported: its word for the channel
    /// has to do, once the limits were sent and had time to come back.
    func testAStagingChannelWhoseLimitsTheBoardNeverReportsIsConfirmedAfterTheWait() {
        rocketWithStagingChannel(height: 30)
        connect()
        rig.report("config_pyro", staging())
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .confirmingPyro)
        rig.report("config_pyro", staging())
        rig.pass(2.5)
        XCTAssertEqual(state, .confirmingPyro, "its limits may be on their way")
        rig.pass(1.25)
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.sent, [.pyro])
    }

    /// Its report is the same whatever the limits are, so it is no word for new
    /// ones.
    func testNewLimitsAreSentToABoardThatNeverReportsThem() {
        rocketWithStagingChannel(height: 30)
        connect()
        rig.report("config_pyro", staging())
        rig.answerAndTakeWrites()
        rig.report("config_pyro", staging())
        rig.waitRunsOut()
        XCTAssertEqual(state, .synced)

        rig.edit { $0.pyro1AscentMinHeightM = 40 }
        XCTAssertEqual(rig.sent, [.pyro, .pyro])
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .confirmingPyro)
        rig.report("config_pyro", staging())
        XCTAssertEqual(state, .synced)
    }

    /// The limits it reported before are no longer its word once the out
    /// computer has told its own copy.
    func testLimitsChangedWithTheFlightComputerOffAreSentWhenItRuns() {
        rocketWithStagingChannel(height: 30, delivered: true)
        connect()
        reportTogether(("config_pyro", staging()), ("config_pyro_lim", limits(30)))
        XCTAssertEqual(state, .synced)
        rig.power(.off)
        reportTogether(("config_pyro", staging(src: "oc")), ("config_pyro_lim", limits(30, src: "oc")))
        rig.edit { $0.pyro1AscentMinHeightM = 40 }
        XCTAssertEqual(state, .waitingForPower([.pyro]))
        XCTAssertEqual(rig.sent, [])
        rig.power(.on)
        XCTAssertEqual(rig.sent, [.pyro])
        rig.answerAndTakeWrites()
        rig.report("config_pyro", staging())
        rig.report("config_pyro_lim", limits(30))
        XCTAssertEqual(state, .confirmingPyro)
        rig.report("config_pyro_lim", limits(40))
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 40)
    }

    /// Only the time the board could take settings counts, and it starts anew
    /// after an interruption. Until then the channels are not shown as the
    /// board's: everything else is.
    func testTheLimitsAreWaitedForOnlyWhileTheBoardCanTakeSettings() {
        rocketWithStagingChannel(height: 30, delivered: true)
        connect()
        rig.report("config_pyro", staging(6))
        XCTAssertTrue(rig.syncer.isMatched(rig.device))
        for stop in [BoardPower.off, .inFlight] {
            rig.pass(2.5)
            rig.power(stop)
            rig.pass(10)
            XCTAssertFalse(rig.syncer.isPyroMatched(rig.device), "\(stop)")
            XCTAssertEqual(rig.settings.pyro1TriggerValue, 5, "\(stop)")
            rig.power(.on)
        }
        rig.pass(2.5)
        XCTAssertFalse(rig.syncer.isPyroMatched(rig.device))
        rig.pass(1.25)
        XCTAssertTrue(rig.syncer.isPyroMatched(rig.device))
        XCTAssertEqual(rig.settings.pyro1TriggerValue, 6)
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 30, "nothing was said of them")
        XCTAssertEqual(rig.sent, [])
    }

    func testABoardInNoRocketIsNotAskedForItsPyroReport() {
        rocketWithStagingChannel(height: 30)
        connect()
        rig.report("config_pyro")
        rig.answerAndTakeWrites()
        let asked = rig.timesAsked
        XCTAssertGreaterThan(asked, 0)
        rig.store.unassignBoard(unit)
        settleMainQueue()
        rig.pass(30)
        XCTAssertEqual(rig.timesAsked, asked)
        XCTAssertEqual(state, .needsRocket(nil))
    }

    /// A board with no staging channel reports no limits when it connects. It
    /// does once it was sent one, right after the channel.
    func testANewStagingChannelIsNotConfirmedBeforeItsLimitsCome() {
        rocketWithStagingChannel(height: 30)
        connect()
        rig.report("config_pyro")
        XCTAssertEqual(rig.sent, [.pyro])
        rig.answerAndTakeWrites()
        rig.report("config_pyro", staging())
        XCTAssertEqual(rig.owed, [.pyro], "its limits are to follow")
        XCTAssertEqual(state, .confirmingPyro)
        rig.report("config_pyro_lim", limits(15))
        XCTAssertEqual(state, .confirmingPyro, "the flight computer holds other limits")
        rig.report("config_pyro_lim", limits(30))
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.sent, [.pyro])
    }

    /// The out computer keeps the last limits it relayed, which the flight
    /// computer may never have taken (a battery pulled in between).
    func testTheOutComputersLimitsConfirmNothing() {
        rocketWithStagingChannel(height: 30)
        rig.connect(answersWrites: false)
        rig.identify()
        rig.power(.off)
        reportTogether(("config_pyro", staging(src: "oc")), ("config_pyro_lim", limits(30, src: "oc")))
        rig.power(.on)
        rig.report("config_pyro", staging())
        XCTAssertEqual(rig.sent, [.pyro])
        rig.answerAndTakeWrites()

        rig.report("config_pyro_lim", limits(30, src: "oc"))
        rig.report("config_pyro", staging())
        XCTAssertEqual(state, .confirmingPyro, "the flight computer's limits are to follow")
        rig.report("config_pyro_lim", limits(30))
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 30)
    }

    /// Nor do they become the rocket's under the flight computer's word for the
    /// rest of the channel.
    func testTheOutComputersLimitsAreNotReadWithTheFlightComputersChannel() {
        rocketWithStagingChannel(height: 30, delivered: true)
        connect()
        rig.power(.off)
        reportTogether(("config_pyro", staging(src: "oc")), ("config_pyro_lim", limits(50, src: "oc")))
        rig.power(.on)
        rig.report("config_pyro", staging(6))
        XCTAssertEqual(rig.settings.pyro1TriggerValue, 5, "its limits are still to come")
        rig.report("config_pyro_lim", limits(40))
        XCTAssertEqual(rig.settings.pyro1TriggerValue, 6)
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 40)
    }

    /// Nor are limits that do not say whose they are.
    func testLimitsThatNameNoSourceAreNotTheFlightComputers() {
        rocketWithStagingChannel(height: 30, delivered: true)
        connect()
        reportTogether(("config_pyro", staging()), ("config_pyro_lim", limits(50, src: nil)))
        XCTAssertEqual(state, .synced)
        XCTAssertFalse(rig.syncer.isPyroMatched(rig.device))
        rig.waitRunsOut()
        XCTAssertTrue(rig.syncer.isPyroMatched(rig.device))
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 30)
    }

    func testTheLimitsAStagingChannelReportsAreReadIntoTheRocket() {
        rocketWithStagingChannel(height: 30, delivered: true)
        connect()
        rig.report("config_pyro", staging())
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 30, "nothing said of them yet")
        rig.report("config_pyro_lim", limits(50))
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 50)
        XCTAssertEqual(rig.sent, [])
    }

    /// The first board of a rocket, whose limits come after they were given up
    /// on: the rocket's second board is owed them all the same.
    func testLimitsThatComeLateAreOwedToTheRocketsOtherBoard() {
        rig.rocket()
        rig.store.moveBoard("OTHER", to: rig.store.rocketOfBoard(unit)!)
        connect()
        rig.report("config_pyro", staging())
        XCTAssertEqual(rig.owned, [.camera], "the camera type is in the same report")
        rig.waitRunsOut()
        XCTAssertEqual(rig.owned, [.camera, .pyro])
        rig.store.delivered(all, to: "OTHER")
        rig.report("config_pyro_lim", limits(50))
        XCTAssertEqual(rig.settings.pyro1AscentMinHeightM, 50)
        XCTAssertEqual(rig.store.owed(to: "OTHER"), [.pyro])
        XCTAssertEqual(rig.owed, [])
    }

    /// With a 0 in one of its limits a channel is refused. The way out may be to
    /// switch it off: the board takes that, and reports what it goes by for the
    /// 0. The 0 stays as typed, so the channel switched on is refused again.
    func testAChannelThatIsOffWithALimitOfZeroIsConfirmed() {
        let zeros: [(name: String, limits: [String: Any?], zero: (inout RocketProfile) -> Void)] = [
            ("tilt since launch", ["p1te": 20], { $0.pyro1MaxTiltEverDeg = 0 }),
            ("min height", ["p1h": 15.0], { $0.pyro1AscentMinHeightM = 0 }),
            ("min climb", ["p1c": 15.0], { $0.pyro1AscentMinClimbMps = 0 }),
            ("delay until", ["p1ut": 0], { $0.pyro1UntilOn = true; $0.pyro1UntilTiltDeg = 0 }),
        ]
        let refused = ActiveRocketSyncer.SyncState.failed(PyroTriggerRule.notSentText(channel: 1))
        for (name, reported, zero) in zeros {
            rig = BoardRig()
            rocketWithStagingChannel(height: 15, delivered: true)
            rig.connectAndReport(["config_pyro": staging()])
            rig.report("config_pyro_lim")
            XCTAssertEqual(state, .synced, name)
            rig.edit { zero(&$0) }
            XCTAssertEqual(state, refused, name)
            XCTAssertEqual(rig.sent, [], name)

            rig.edit { $0.pyro1Enabled = false }
            XCTAssertEqual(rig.sent, [.pyro], name)
            let typed = rig.settings!
            rig.takeWrites()
            rig.report("config_pyro", staging().merging(["p1e": false]) { $1 })
            rig.report("config_pyro_lim", reported)
            XCTAssertEqual(state, .synced, name)
            XCTAssertEqual(rig.owed, [], name)
            rig.pass(300)
            XCTAssertEqual(rig.sent, [.pyro], name)
            XCTAssertTrue(ConfigGroup.pyro.same(rig.settings, typed), "\(name): the 0 is still there")

            rig.edit { $0.pyro1Enabled = true }
            XCTAssertEqual(state, refused, name)
            XCTAssertEqual(rig.sent, [.pyro], name)
        }
    }

    /// On, the channel is refused with the 0, though the board has just
    /// confirmed what a rocket goes by for it: it was never sent the 0.
    func testAChannelThatIsOnWithALimitOfZeroIsRefused() {
        let zeros: [(name: String, zero: (inout RocketProfile) -> Void)] = [
            ("tilt since launch", { $0.pyro1MaxTiltEverDeg = 0 }),
            ("min height", { $0.pyro1AscentMinHeightM = 0 }),
            ("min climb", { $0.pyro1AscentMinClimbMps = 0 }),
            ("delay until", { $0.pyro1UntilOn = true; $0.pyro1UntilTiltDeg = 0 }),
        ]
        for (name, zero) in zeros {
            rig = BoardRig()
            rocketWithStagingChannel(height: 15)
            rig.edit { $0.pyro1MaxTiltEverDeg = 20 }
            connect()
            rig.report("config_pyro")
            rig.answerAndTakeWrites()
            reportTogether(("config_pyro", staging()), ("config_pyro_lim", ["p1te": 20]))
            XCTAssertEqual(state, .synced, name)

            rig.edit { zero(&$0) }
            XCTAssertEqual(state, .failed(PyroTriggerRule.notSentText(channel: 1)), name)
            XCTAssertEqual(rig.owed, [.pyro], name)
            XCTAssertEqual(rig.sent, [.pyro], name)
        }
    }

    // MARK: - The report that confirms pyro

    /// Whatever digits were typed, the flight computer's rounded report of them
    /// confirms them.
    func testEveryKindOfPyroChannelIsConfirmedByItsRoundedReport() {
        rig.rocket { p in
            p.pyro1Enabled = true
            p.pyro1TriggerMode = PyroTriggerRule.modeTimeAfterApogee
            p.pyro1TriggerValue = 1.234567
            p.pyro2Enabled = true
            p.pyro2TriggerMode = PyroTriggerRule.modeAltitudeOnDescent
            p.pyro2TriggerValue = 30.48
            p.pyro3Enabled = true
            p.pyro3TriggerMode = PyroTriggerRule.modeTimeAfterLaunch
            p.pyro3TriggerValue = 3.14159
            p.pyro3AscentMinHeightM = 91.44
            p.pyro3AscentMinClimbMps = 30.48
            p.pyro4Enabled = true
            p.pyro4TriggerMode = PyroTriggerRule.modeTimeAfterBurnout
            p.pyro4TriggerValue = 0.777
            p.pyro4UntilOn = true
            p.pyro4UntilTiltDeg = 12
            p.pyro4UntilMaxDelayS = 2.34567
        }
        let typed = rig.settings!
        connect()
        rig.report("config_pyro")
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .confirmingPyro)
        reportTogether(
            ("config_pyro", ["p1e": true, "p1m": 0, "p1v": 1.2, "p2e": true, "p2m": 1, "p2v": 30.5,
                             "p3e": true, "p3m": 2, "p3v": 3.14, "p3t": Int(typed.pyro3MaxTiltDeg),
                             "p4e": true, "p4m": 3, "p4v": 0.78, "p4t": Int(typed.pyro4MaxTiltDeg)]),
            ("config_pyro_lim", ["p1te": nil, "p1h": nil, "p1c": nil, "p1ut": nil, "p1um": nil,
                                 "p3te": Int(typed.pyro3MaxTiltEverDeg), "p3h": 91.4, "p3c": 30.5, "p3ut": 0,
                                 "p3um": 10.0, "p4te": Int(typed.pyro4MaxTiltEverDeg), "p4h": 15.0, "p4c": 15.0,
                                 "p4ut": 12, "p4um": 2.35]))
        XCTAssertEqual(state, .synced)
        XCTAssertTrue(ConfigGroup.pyro.same(rig.settings, typed), "the rocket keeps its own digits")
        XCTAssertEqual(rig.sent, [.pyro])
    }

    /// The out computer passes the flight computer's report on when it changes,
    /// so none comes by itself from one that already held what was written. The
    /// app asks once the write was taken, whatever the telemetry's rate is, and
    /// again every 5 s.
    func testAPyroReportThatDoesNotComeIsAskedForEveryFiveSeconds() {
        rig.rocket(own: [.pyro], delivered: true)
        connect()
        rig.report("config_pyro")
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .synced)

        rig.edit { $0.pyro1Enabled = true }
        rig.pass(60)
        XCTAssertEqual(rig.timesAsked, 0, "the board has not acknowledged it")
        rig.answer()
        XCTAssertEqual(state, .confirmingPyro)
        rig.pass(1.2, every: 0.1)
        XCTAssertEqual(rig.timesAsked, 0, "its flight computer has had no time to take it")
        rig.pass(0.1)
        XCTAssertEqual(rig.timesAsked, 1)
        rig.pass(4.9, every: 0.1)
        XCTAssertEqual(rig.timesAsked, 1)
        rig.pass(0.2, every: 0.1)
        XCTAssertEqual(rig.timesAsked, 2)
        for asked in 3...20 {
            rig.pass(5)
            XCTAssertEqual(rig.timesAsked, asked)
        }
        rig.report("config_pyro", ["p1e": true])
        XCTAssertEqual(state, .synced)
        rig.pass(60)
        XCTAssertEqual(rig.timesAsked, 20)
    }

    /// While the flight computer is off there is nobody to ask. Asked once, it
    /// is not asked at once again for the same write.
    func testAPyroReportIsNotAskedForWhileTheBoardCannotTakeSettings() {
        rig.rocket(own: [.pyro])
        connect()
        rig.report("config_pyro")
        rig.answerAndTakeWrites()
        let asked = rig.timesAsked
        rig.power(.off)
        rig.pass(60)
        XCTAssertEqual(rig.timesAsked, asked)
        rig.power(.on)
        XCTAssertEqual(rig.timesAsked, asked)
        rig.pass(3.75)
        XCTAssertEqual(rig.timesAsked, asked)
        rig.pass(1.25)
        XCTAssertEqual(rig.timesAsked, asked + 1)
    }

    // MARK: - A board whose family is not known

    /// It gets every setting, as every board did before Beetles were told
    /// apart, and every setting is read from it.
    func testABoardOfUnknownFamilyHasEveryGroup() {
        rig.rocket(own: all)
        rig.connectAndReport()
        XCTAssertNil(rig.device.boardFamily)
        XCTAssertEqual(rig.sent, ConfigGroup.allCases)
        rig.takeWrites()
        rig.report("config_pyro")
        XCTAssertEqual(rig.syncer.sentGroups, ConfigGroup.allCases)
        XCTAssertEqual(state, .synced)

        rig = BoardRig()
        rig.rocket()
        rig.connectAndReport()
        rig.report("config_region")
        XCTAssertEqual(rig.owned, all)
        XCTAssertEqual(rig.syncer.readGroups, ConfigGroup.allCases)
        XCTAssertEqual(rig.sent, [])
    }

    /// Its firmware names no board, and the flight computer's identity comes
    /// last. What does not apply to a Beetle is then no longer waited for.
    func testABoardThatTurnsOutToBeABeetleNeedsOnlyWhatABeetleHas() {
        rig.rocket { $0.pidKp = 0.2; $0.imuRateHz = 960 }
        rig.connect(answersWrites: false)
        rig.power(.off)
        rig.reportAll(outComputersCopies)
        XCTAssertEqual(state, .waitingForPower([.pid, .imuRate]))
        rig.feed(#"{"type":"fc_identity","fc_fw":"test","fc_board":"M2"}"#)
        XCTAssertEqual(state, .waitingForPower([.imuRate]))

        rig.power(.on)
        rig.reportAll()
        XCTAssertEqual(rig.sent, [.imuRate])
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.owned, [.pid, .imuRate, .imuOrient, .gnssLog, .pyro], "nothing of its fins is read")
    }

    // MARK: - An edit cut short

    /// The app was killed after the first of an edit's two writes: the board is
    /// owed the group, and the rocket has the value from before. The board gets
    /// that once more. (The other way round, its report would undo the edit.)
    func testAnEditCutShortSendsTheValueFromBeforeAgain() throws {
        rig.rocket(delivered: true) { $0.pidKp = 0.2 }
        let settings = rig.directory.appendingPathComponent("RocketSettings").path
        try FileManager.default.setAttributes([.posixPermissions: 0o500], ofItemAtPath: settings)
        rig.edit { $0.pidKp = 0.3 }
        rig.openApp()
        try FileManager.default.setAttributes([.posixPermissions: 0o700], ofItemAtPath: settings)
        XCTAssertEqual(rig.owed, [.pid])

        rig.connectAndReport(["config": ["kp": 0.2]])
        XCTAssertEqual(rig.sent, [.pid])
        rig.takeWrites()
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.settings.pidKp, 0.2)
        rig.openApp()
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(rig.settings.pidKp, 0.2)
    }

    /// The board reports PID gains to four decimals. An edit of the fifth is an
    /// edit all the same, and the report that rounds it does not undo it.
    func testAnEditNoReportCanShowIsSent() {
        rig.rocket { $0.pidKp = 0.2 }
        rig.connectAndReport()
        rig.takeWrites()
        rig.edit { $0.pidKp = 0.20001 }
        XCTAssertEqual(rig.payloads(of: 13).count, 2)
        rig.takeWrites()
        rig.report("config", ["kp": 0.2])
        XCTAssertEqual(rig.settings.pidKp, 0.20001)
        XCTAssertEqual(state, .synced)
    }

    // MARK: - A phone that is full

    private let notSaved = ActiveRocketSyncer.SyncState.failed(
        "Settings not sent: the last change could not be saved on this phone. Check its free storage.")

    /// After a restart the app knows nothing of a move that was not saved: the
    /// board is in its old rocket, owed nothing. With the new one's settings on
    /// it they would be read into the old one, and its other boards sent them,
    /// pyro channels too.
    func testABoardIsSentNothingWhileItsMoveIsNotSaved() {
        let atlas = rig.rocket(delivered: true) { $0.pidKp = 0.2; $0.pyro1Enabled = true }
        rig.store.moveBoard("OTHER", to: atlas)
        rig.store.delivered(all, to: "OTHER")
        let comet = rig.store.addRocket(name: "Comet").id
        rig.store.edit(comet) { $0.pidKp = 0.55; $0.pyro2Enabled = true }
        let reports: [String: [String: Any?]] = ["config": ["kp": 0.2], "config_pyro": ["p1e": true]]
        rig.connectAndReport(reports)
        XCTAssertEqual(state, .synced)

        rig.phoneIsFull(true)
        rig.store.moveBoard(unit, to: comet)
        settleMainQueue()
        rig.pass(10)
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(state, notSaved)

        rig.openApp()
        rig.phoneIsFull(false)
        rig.connectAndReport(reports)
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.store.rocketOfBoard(unit), atlas)
        XCTAssertEqual(rig.settings.pidKp, 0.2)
        XCTAssertFalse(rig.settings.pyro2Enabled)
        XCTAssertTrue(rig.store.owed(to: "OTHER").isDisjoint(with: [.pid, .pyro]))
    }

    /// Storage is freed outside the app: what could not be saved is tried again
    /// when the app comes back, when it is left, and at a connect.
    func testAMoveIsSentOnceItIsSaved() {
        for again in [UIApplication.didEnterBackgroundNotification,
                      UIApplication.willEnterForegroundNotification, nil] {
            rig = BoardRig()
            rig.rocket(delivered: true) { $0.pidKp = 0.2 }
            let comet = rig.store.addRocket(name: "Comet").id
            rig.store.edit(comet) { $0.pidKp = 0.55 }
            rig.connectAndReport(["config": ["kp": 0.2]])
            rig.phoneIsFull(true)
            rig.store.moveBoard(unit, to: comet)
            settleMainQueue()
            rig.notifications.post(name: UIApplication.didEnterBackgroundNotification, object: nil)
            settleMainQueue()
            XCTAssertEqual(state, notSaved, "no room yet")

            rig.phoneIsFull(false)
            rig.pass(5)
            XCTAssertEqual(rig.sent, [])
            if let again {
                rig.notifications.post(name: again, object: nil)
                settleMainQueue()
            } else {
                rig.disconnect()
                rig.connectAndReport(["config": ["kp": 0.2]])
            }
            XCTAssertEqual(rig.sent, [.pid], "\(String(describing: again))")
            rig.takeWrites()
            XCTAssertEqual(state, .synced)
            rig.openApp()
            XCTAssertEqual(rig.store.rocketOfBoard(unit), comet)
            XCTAssertEqual(rig.owed, [])
        }
    }

    /// A new rocket whose first settings can't be saved is gone once the app is
    /// closed. A board put in it is sent none of them, and is where it was then.
    func testABoardIsSentNothingOfARocketThatIsNotSaved() {
        let atlas = rig.rocket(delivered: true) { $0.pidKp = 0.2 }
        let reports: [String: [String: Any?]] = ["config": ["kp": 0.2]]
        rig.connectAndReport(reports)
        XCTAssertEqual(state, .synced)
        rig.phoneIsFull(true, folder: "RocketSettings")
        rig.rocket("Comet") { $0.pidKp = 0.55; $0.pyro2Enabled = true }
        rig.pass(10)
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(state, notSaved)
        XCTAssertTrue(rig.store.changesUnsaved)

        rig.openApp()
        rig.phoneIsFull(false, folder: "RocketSettings")
        XCTAssertEqual(rig.store.rockets.map(\.name), ["Atlas"])
        rig.connectAndReport(reports)
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.store.rocketOfBoard(unit), atlas)
        XCTAssertEqual(rig.settings?.pidKp, 0.2)
    }

    /// Only the settings can't be saved: that holds nothing back.
    func testAnEditThatIsNotSavedIsSent() {
        rig.rocket(delivered: true) { $0.pidKp = 0.2 }
        rig.connectAndReport(["config": ["kp": 0.2]])
        rig.phoneIsFull(true, folder: "RocketSettings")
        rig.edit { $0.pidKp = 0.3 }
        XCTAssertTrue(rig.store.changesUnsaved)
        XCTAssertEqual(rig.sent, [.pid])
        rig.takeWrites()
        XCTAssertEqual(state, .synced)
        XCTAssertTrue(rig.store.changesUnsaved)
        rig.phoneIsFull(false, folder: "RocketSettings")
    }

    /// Nothing is sent, so no screen may say that it is sent now. What was sent
    /// before is still confirmed.
    func testABoardTakesNoSettingsWhileTheyAreNotSent() {
        rig.rocket(delivered: true)
        rig.connectAndReport()
        rig.edit { $0.pidKp = 0.3 }
        XCTAssertTrue(rig.syncer.canTakeSettings(rig.device))
        rig.phoneIsFull(true)
        rig.edit { $0.imuRateHz = 960 }
        XCTAssertTrue(rig.store.boardsUnsaved)
        XCTAssertFalse(rig.syncer.canTakeSettings(rig.device))
        rig.takeWrites()
        XCTAssertEqual(rig.owed, [.imuRate])
        XCTAssertEqual(rig.sent, [.pid])
        rig.phoneIsFull(false)
        rig.store.saveAgain()
        settleMainQueue()
        XCTAssertTrue(rig.syncer.canTakeSettings(rig.device))
        XCTAssertEqual(rig.sent, [.pid, .imuRate])
    }

    /// The board has what its rocket says, but the move is gone once the app is
    /// closed.
    func testAChangeThatIsNotSavedIsSaidWithNothingToSend() {
        rig.rocket(delivered: true)
        let comet = rig.store.addRocket(name: "Comet").id
        rig.connectAndReport()
        XCTAssertEqual(state, .synced)
        rig.phoneIsFull(true)
        rig.store.moveBoard(unit, to: comet)
        settleMainQueue()
        XCTAssertEqual(state, notSaved)
        rig.power(.off)
        XCTAssertEqual(state, notSaved)
        rig.phoneIsFull(false)
    }

    // MARK: - The out computer's word

    /// With the flight computer off the out computer reports alone: copies of
    /// what it relayed, or defaults if it was erased. None of that replaces a
    /// value the rocket owns. Once the flight computer has answered, what still
    /// names the out computer as its source does not either.
    func testTheOutComputersWordReplacesNothingTheRocketOwns() {
        rig.rocket(own: all, delivered: true) {
            $0.servoHz = 50
            $0.pidKp = 0.5
            $0.servoControlEnabled = false
            $0.gainScheduleEnabled = false
            $0.rollDelayMs = 500
            $0.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90)]
            $0.pnNavGain = 3
            $0.finRingMode = 1
            $0.cameraType = 1
            $0.imuOrientSetting = 8
            $0.imuRateHz = 960
            $0.gnssLogSetting = RocketProfile.gnssLogReduced
            $0.antennaOffset = AntennaOffset(known: true, xMm: 1, yMm: 2, zMm: 3)
            $0.batteryType = BatteryType.lifepo4.rawValue
            $0.pyro1Enabled = true
        }
        let before = rig.settings!
        for g in ConfigGroup.allCases {
            XCTAssertFalse(g.sameOnWire(before, .makeDefault(name: "")), "\(g) would not show")
        }

        rig.connect()
        rig.power(.off)
        rig.reportAll(outComputersCopies)
        XCTAssertEqual(state, .waitingForPower([]))
        XCTAssertEqual(rig.settings, before)
        rig.power(.starting)
        rig.reportAll(outComputersCopies)
        XCTAssertEqual(rig.settings, before)

        rig.power(.on)
        rig.reportAll(outComputersCopies)
        XCTAssertEqual(state, .reading, "the flight computer has yet to answer")
        XCTAssertEqual(rig.settings, before)
        rig.report("config_pyro", ["p1e": true, "camsrc": "oc"])
        XCTAssertEqual(state, .synced)
        for g in [ConfigGroup.servoEnable, .gainSchedule, .camera, .antennaOffset, .pyro] {
            XCTAssertTrue(g.same(rig.settings, before), "\(g)")
        }
        XCTAssertEqual(rig.sent, [])
    }

    // MARK: - The rocket goes before the hardware ID comes

    /// The syncer was attached when nobody knew which board this is.
    func testUnassigningAndDeletingTheRocketOfABoardWhoseIDCameLate() {
        let atlas = rig.rocket("Atlas") { $0.pidKp = 0.2 }
        rig.connect(answersWrites: false)
        rig.power(.on)
        rig.report("config", ["kp": 0.9])
        rig.report("config_pyro")
        XCTAssertEqual(state, .reading)
        rig.store.unassignBoard(unit)
        settleMainQueue()
        rig.identify()
        XCTAssertEqual(state, .needsRocket(nil))
        XCTAssertEqual(rig.sent, [])

        rig.store.moveBoard(unit, to: atlas)
        settleMainQueue()
        XCTAssertEqual(rig.sent, [.pid])
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .synced)

        rig.store.unassignBoard(unit)
        settleMainQueue()
        XCTAssertEqual(state, .needsRocket(nil))
        XCTAssertNil(rig.store.activeId)
        rig.report("config", ["kp": 0.7])
        XCTAssertEqual(rig.store.settings(of: atlas)?.pidKp, 0.2, "nothing is read from it")

        rig.store.moveBoard(unit, to: atlas)
        settleMainQueue()
        XCTAssertEqual(rig.payloads(of: 13).count, 1, "it was sent that on this connection")
        XCTAssertFalse(rig.owed.contains(.pid), "and has it")
        rig.answerAndTakeWrites()
        rig.report("config_pyro")
        XCTAssertEqual(state, .synced)

        rig.store.deleteRocket(atlas)
        settleMainQueue()
        XCTAssertEqual(state, .needsRocket(nil))
        XCTAssertNil(rig.store.activeId)
        rig.rocket("Borealis")
        XCTAssertEqual(rig.settings.pidKp, 0.2, "what it was sent, not its older report")
        XCTAssertEqual(rig.payloads(of: 13).count, 1)
    }

    // MARK: - What a board does not take

    /// The value changes while the older one is on its way.
    func testAnOlderValueTheBoardTookDeliversNothing() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        reportTogether(("config", [:]), ("config_pyro", [:]))
        rig.answer()
        rig.edit { $0.pidKp = 0.3 }
        XCTAssertEqual(rig.payloads(of: 13).count, 2)
        rig.takeWrites()
        XCTAssertEqual(rig.owed, [.pid])
        XCTAssertEqual(state, .sending([.pid]))
        rig.answerAndTakeWrites()
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(rig.syncer.sentGroups, [.pid])
    }

    /// The newer one is a value the rocket would refuse, so it is never
    /// written. The board then has the older one, and is still owed the newer:
    /// the rocket does not go back to what the board took.
    func testAValueThatCannotBeSentIsNotUndoneByTheOneBeforeIt() {
        rig.rocket(own: [.servo], delivered: true)
        rig.connectAndReport()
        rig.edit { $0.servoHz = 100 }
        rig.answer()
        rig.edit { $0.servoHz = 30 }
        XCTAssertEqual(rig.payloads(of: 12).count, 1)
        rig.takeWrites()
        rig.pass(10)
        XCTAssertEqual(rig.settings.servoHz, 30)
        XCTAssertEqual(rig.owed, [.servo])
        XCTAssertEqual(state, .failed("Servo not sent: Frequency must be 40 to 400 Hz. "
                                      + "Change it in the rocket's settings."))
    }

    func testAFailedWriteIsSaidAndMadeAgainForAnotherValueSendAllOrTheNextConnect() {
        rig.rocket { $0.imuRateHz = 960; $0.gnssLogSetting = RocketProfile.gnssLogReduced }
        connect()
        reportTogether(("config", ["irate": 1920]), ("config_pyro", [:]))
        XCTAssertEqual(rig.sent, [.imuRate, .gnssLog])
        rig.answer(failing: [.imuRate])
        rig.takeWrites()
        XCTAssertEqual(state, .failed("The board did not take: IMU rate. They are sent again at the next "
                                      + "connect, or with Send All Settings to Board."))
        XCTAssertEqual(rig.owed, [.imuRate])
        XCTAssertEqual(rig.syncer.sentGroups, [.gnssLog], "the other one went")
        rig.report("config", ["irate": 1920])
        XCTAssertEqual(rig.payloads(of: 67).count, 1, "not by itself")
        XCTAssertEqual(rig.settings.imuRateHz, 960)

        rig.edit { $0.imuRateHz = 3840 }
        XCTAssertEqual(rig.payloads(of: 67).count, 2)
        rig.answer(failing: [.imuRate])
        rig.syncer.sendAllSettings()
        settleMainQueue()
        XCTAssertEqual(rig.payloads(of: 67).count, 3)
        rig.answer(failing: [.imuRate])
        rig.disconnect()

        connect()
        reportTogether(("config", ["irate": 1920]), ("config_pyro", [:]))
        XCTAssertEqual(rig.payloads(of: 67).count, 1)
        rig.answerAndTakeWrites()
        XCTAssertFalse(rig.owed.contains(.imuRate))
    }

    /// A write that fails says nothing of the ones before it.
    func testAFailedWriteLeavesPyroWaitingForItsReport() {
        rig.rocket { $0.pyro1Enabled = true }
        connect()
        reportTogether(("config", [:]), ("config_pyro", [:]))
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .confirmingPyro)
        rig.edit { $0.pidKp = 0.2 }
        rig.answer(failing: [.pid])
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        rig.report("config_pyro", ["p1e": true])
        XCTAssertEqual(rig.owed, [.pid])
    }

    /// Like the pyro channels a rocket would refuse (#1775): held back, said,
    /// and the rest goes.
    func testAnAntennaOffsetTheRocketWouldRefuseIsNotSentAndTheRestIs() {
        rig.rocket {
            $0.pidKp = 0.2
            $0.antennaOffset = AntennaOffset(known: true, xMm: 2001, yMm: 0, zMm: 0)
            $0.gnssLogSetting = RocketProfile.gnssLogReduced
        }
        rig.connectAndReport()
        XCTAssertEqual(rig.sent, [.pid, .gnssLog])
        rig.takeWrites()
        XCTAssertEqual(rig.owed, [.antennaOffset])
        XCTAssertEqual(state, .failed("GNSS antenna offset not sent: Board X, Y and Z must be within 2000 mm either way. "
                                      + "Change it in the rocket's settings."))
        XCTAssertEqual(rig.settings.antennaXMm, 2001, "the board's own offset does not replace it")

        rig.edit { $0.antennaXMm = 2000 }
        XCTAssertEqual(rig.sent, [.pid, .gnssLog, .antennaOffset])
        rig.takeWrites()
        XCTAssertEqual(state, .synced)
    }

    /// Only what the board is owed can be held back. A Beetle is owed no
    /// antenna offset, and a flight computer may hold pyro channels from before
    /// the check: they are read, not sent.
    func testAValueTheBoardIsNotOwedIsNotSaidToBeHeldBack() {
        rig.rocket { $0.antennaOffset = AntennaOffset(known: true, xMm: 2001, yMm: 0, zMm: 0) }
        rig.connectAndReport(["config_identity": ["fw": "f204e64-m2+20261201-1000"],
                              "config_pyro": ["p3e": true, "p3m": 1, "p3v": 10]])
        XCTAssertEqual(rig.settings.pyro3TriggerValue, 10)
        XCTAssertEqual(state, .synced)
    }

    // MARK: - An erased flight computer

    func testPyroAloneTellsThatAFlightComputerWasErased() {
        let id = rocketWithStagingChannel(height: 30, delivered: true)
        connect()
        rig.report("config_pyro", ["fnv": false])
        XCTAssertEqual(state, .needsRocket(.erased))
        XCTAssertNil(rig.store.rocketOfBoard(unit))
        XCTAssertEqual(rig.store.lastRocket(of: unit), id)
        XCTAssertEqual(rig.store.settings(of: id)?.pyro1Enabled, true)
        XCTAssertEqual(rig.sent, [])
    }

    /// Four channels off with nothing stored is a flight computer's default,
    /// not the rocket's choice of the same.
    func testChannelsOffAreSentToAFlightComputerWithNothingStored() {
        rig.rocket(own: [.pyro])
        connect()
        rig.report("config_pyro", ["fnv": false])
        XCTAssertEqual(rig.sent, [.pyro])
        rig.answerAndTakeWrites()
        rig.report("config_pyro", ["fnv": false])
        XCTAssertEqual(state, .confirmingPyro)
        rig.report("config_pyro")
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.sent, [.pyro])
    }

    /// What its first answer said counts, whatever it took since: the rest of
    /// its report may still be on its way.
    func testAFlightComputerWithNothingStoredIsAskedAboutWhenTheRestOfItsReportComes() {
        let waypoint = RollWaypoint(timeSeconds: 1, angleDeg: 90)
        rig.rocket(own: [.rollProfile], delivered: true) { $0.rollWaypoints = [waypoint] }
        rig.edit { $0.pyro1Enabled = true }
        connect()
        rig.report("config_pyro", ["fnv": false])
        XCTAssertEqual(rig.sent, [.pyro])
        rig.answerAndTakeWrites()
        rig.report("config_pyro", ["p1e": true, "p1v": rig.settings.pyro1TriggerValue])
        XCTAssertEqual(state, .synced)

        let id = rig.store.rocketOfBoard(unit)
        rig.report("config_roll")
        XCTAssertEqual(state, .needsRocket(.erased))
        XCTAssertEqual(rig.store.settings(of: id)?.rollWaypoints.count, 1)
    }

    /// Its flight stabilization settings and its tilt limits are two reports. The first
    /// says that it was erased, before any of it is read, and firmware of
    /// November 2026 sends no second.
    func testAnErasedFlightComputerIsKnownByItsFlightStabilizationBeforeItsTiltLimitsCome() {
        let id = rig.rocket(own: [.flightStabilization], delivered: true) {
            $0.pnNavGain = 5.51
            $0.pnMinSpeed = 21
            $0.pnTiltLimitBoostDeg = 25
            $0.pnTiltLimitCoastDeg = 32.5
        }
        rig.store.moveBoard("OTHER", to: id)
        rig.store.delivered(all, to: "OTHER")
        connect()
        rig.report("config")
        rig.report("config_pyro", ["fnv": false])
        rig.report("config_guid")
        XCTAssertEqual(state, .needsRocket(.erased))
        rig.report("config_tilt")
        XCTAssertEqual(state, .needsRocket(.erased))
        XCTAssertEqual(rig.store.settings(of: id)?.pnNavGain, 5.51)
        XCTAssertEqual(rig.store.settings(of: id)?.pnMinSpeed, 21)
        XCTAssertFalse(rig.store.owed(to: "OTHER").contains(.flightStabilization))
    }

    /// The first answer on a connection counts: a flight computer erased since
    /// is asked about at the next. Its four channels off are not read meanwhile.
    func testAFlightComputerErasedWhileConnectedIsAskedAboutAtTheNextConnect() {
        let id = rocketWithStagingChannel(height: 30, delivered: true)
        connect()
        reportTogether(("config_pyro", staging()), ("config_pyro_lim", limits(30)))
        rig.report("config_pyro", ["fnv": false])
        XCTAssertEqual(rig.store.rocketOfBoard(unit), id)
        XCTAssertEqual(rig.settings.pyro1Enabled, true)
        rig.disconnect()
        connect()
        rig.report("config_pyro", ["fnv": false])
        XCTAssertEqual(state, .needsRocket(.erased))
    }

    // MARK: - The wait for an answer

    /// Only the time the board could take settings counts, and it starts anew
    /// after an interruption. A connection's time is its own.
    func testTheWaitRunsOnlyWhileTheBoardCanTakeSettings() {
        func hold(_ held: Bool) {
            rig.held = held
            rig.syncer.refresh()
            settleMainQueue()
        }
        rig.rocket { $0.pidKp = 0.2 }
        rig.connect()
        rig.identify()
        rig.report("config")
        rig.pass(60)
        XCTAssertFalse(rig.syncer.isMatched(rig.device), "no telemetry yet")
        let interruptions: [(name: String, start: () -> Void, end: () -> Void)] = [
            ("off", { self.rig.power(.off) }, {}),
            ("starting", { self.rig.power(.starting) }, {}),
            ("in flight", { self.rig.power(.inFlight) }, {}),
            ("a firmware update", { hold(true) }, { hold(false) }),
            ("a download", { self.rig.device.isDownloading = true }, { self.rig.device.isDownloading = false }),
        ]
        for (name, start, end) in interruptions {
            rig.power(.on)
            rig.pass(2.5)
            start()
            rig.pass(60)
            end()
            settleMainQueue()
            XCTAssertFalse(rig.syncer.isMatched(rig.device), name)
            XCTAssertEqual(rig.sent, [], name)
        }
        rig.power(.on)
        rig.pass(2.5)
        rig.disconnect()

        rig.connect()
        rig.power(.on)
        rig.identify()
        rig.report("config")
        rig.pass(2.5)
        XCTAssertFalse(rig.syncer.isMatched(rig.device))
        XCTAssertEqual(state, .reading)
        rig.pass(1.25)
        XCTAssertTrue(rig.syncer.isMatched(rig.device))
        XCTAssertEqual(rig.sent, [.pid])
    }

    /// Until the board is matched, its settings screen, its pyro sheet and its
    /// fin test show no settings, but this.
    func testWhatIsSaidUntilTheBoardIsMatched() {
        func says(_ text: String, line: UInt = #line) {
            XCTAssertFalse(rig.syncer.isMatched(rig.device), line: line)
            XCTAssertFalse(rig.syncer.isPyroMatched(rig.device), line: line)
            XCTAssertEqual(rig.syncer.waitingText(for: rig.device), text, line: line)
        }
        let reading = "Reading this board's settings..."
        let id = rig.store.addRocket(name: "Atlas").id
        rig.connect()
        says(reading)
        rig.identify()
        rig.power(.on)
        rig.reportAll()
        says("Not in a rocket. Choose the rocket this board flies in")

        rig.disconnect()
        rig.store.moveBoard(rig.unitID, to: id)
        rig.connect()
        rig.identify()
        says(reading)
        rig.power(.off)
        rig.report("config")
        says("Power on the flight computer to check its settings.")
        rig.power(.on)
        says(reading)
        rig.reportAll()
        XCTAssertTrue(rig.syncer.isMatched(rig.device))
        XCTAssertTrue(rig.syncer.isPyroMatched(rig.device))
    }

    /// Time in which the board only repeats what it last heard of its flight
    /// computer does not count. What was heard before it does.
    func testOldDataPausesTheWait() {
        rig.rocket { $0.pidKp = 0.2 }
        rig.connect()
        rig.power(.on)
        rig.identify()
        rig.report("config")
        rig.pass(2.5)
        rig.power(.stale)
        rig.pass(60)
        XCTAssertFalse(rig.syncer.isMatched(rig.device))
        rig.power(.on)
        XCTAssertFalse(rig.syncer.isMatched(rig.device))
        rig.pass(1.25)
        XCTAssertTrue(rig.syncer.isMatched(rig.device))
    }

    // MARK: - What a link has shown

    /// It goes with the link: the next one starts from nothing.
    func testWhatALinkHasShownGoesWithIt() {
        rig.rocket { $0.pidKp = 0.2 }
        rig.connectAndReport()
        rig.takeWrites()
        XCTAssertEqual(rig.sent, [.pid])
        let device = rig.device!
        XCTAssertTrue(device.settingsLink.hasReadback)
        XCTAssertTrue(device.settingsLink.flightComputerReported)
        XCTAssertTrue(device.settingsLink.calibrationsSynced)

        rig.disconnect()
        XCTAssertFalse(device.settingsLink.hasReadback)
        XCTAssertFalse(device.settingsLink.flightComputerReported)
        XCTAssertFalse(device.settingsLink.calibrationsSynced)
        XCTAssertTrue(device.settingsLink.sent.isEmpty)
        XCTAssertEqual(device.settingsLink.writes, 0)
        XCTAssertFalse(device.settingsLink.isIdentified)
    }

    // MARK: - Calibrations

    private func magCal(x: Int16) -> MagCalData {
        MagCalData(offsetX: x, offsetY: 2, offsetZ: 3, fieldR_uT: 50, residualUT: 1, calibratedOnUnitID: unit,
                   calibratedAt: Date(timeIntervalSince1970: 0))
    }

    private func sensorCal(x: Int16) -> SensorCalData {
        SensorCalData(gyroX: x, gyroY: 2, gyroZ: 3, hgX: 0.5, hgY: 1, hgZ: 2, calibratedOnUnitID: unit,
                      calibratedAt: Date(timeIntervalSince1970: 0))
    }

    private func magStatus(_ subType: MagCalSubType, x: Int16 = 0) -> MagCalStatus {
        MagCalStatus(subType: subType, coverageBins: 26, sampleCount: 1000, instantaneousFieldUT: 48,
                     offsetX: x, offsetY: 2, offsetZ: 3, fieldR_uT: 50, residualUT: 1, rejectCode: .ok,
                     coverageMask: 0, liveX_uT: 0, liveY_uT: 0, liveZ_uT: 0, partialMask: 0)
    }

    /// What the flight computer answers when it is asked. nil: it has none.
    private func answers(mag: Int16?, gyro: Int16?) {
        rig.device.magCalStatus = mag.map { magStatus(.applied, x: $0) } ?? magStatus(.idle)
        rig.device.sensorCalStatus = SensorCalStatus(valid: gyro != nil, gyroX: gyro ?? 0,
                                                     gyroY: gyro == nil ? 0 : 2, gyroZ: gyro == nil ? 0 : 3,
                                                     hgX: gyro == nil ? 0 : 0.5, hgY: gyro == nil ? 0 : 1,
                                                     hgZ: gyro == nil ? 0 : 2)
        settleMainQueue()
    }

    /// The first offset of every calibration sent: magnetometer, then gyro.
    private var calsSent: [[UInt8]] { [rig.payloads(of: 55).map { $0[0] }, rig.payloads(of: 62).map { $0[0] }] }

    /// How often each was asked for. The device asks once itself (#1629).
    private var calsAsked: [Int] { [rig.payloads(of: 61).count, rig.payloads(of: 63).count] }

    private var calAdvisories: [CalibrationSync.Advisory] {
        [rig.syncer.magCalAdvisory, rig.syncer.sensorCalAdvisory]
    }

    /// #2157 T09-S3: the phone's copies went to the board at every connect,
    /// over what it had measured itself since, or another phone had.
    func testTheBoardsOwnCalibrationsAreKeptAndNeverWrittenOver() {
        rig.store.saveMagCal(magCal(x: 1), for: unit)
        rig.store.saveSensorCal(sensorCal(x: 4), for: unit)
        rig.rocket("Atlas")
        connect()
        let before = calsAsked
        rig.report("config")
        XCTAssertEqual(calsAsked, before, "not before the flight computer has answered")
        rig.report("config_pyro")
        XCTAssertEqual(calsAsked, before.map { $0 + 1 })
        XCTAssertEqual(calsSent, [[], []], "it is read first")

        answers(mag: 7, gyro: 8)
        let kept = rig.store.calibrations(of: unit)
        XCTAssertEqual(kept.mag?.offsetX, 7)
        XCTAssertEqual(kept.mag?.calibratedAt, rig.now)
        XCTAssertNil(kept.mag?.rocketId, "nobody knows where it was made")
        XCTAssertEqual(kept.sensor?.gyroX, 8)
        XCTAssertEqual(calAdvisories, [.none, .none], "and nobody is asked")

        // They are the board's, whatever rocket it is in: once per connection.
        rig.reportAll()
        rig.edit { $0.pidKp = 0.2 }
        rig.rocket("Borealis")
        rig.store.unassignBoard(unit)
        settleMainQueue()
        rig.rocket("Cirrus")
        XCTAssertEqual(calsAsked, before.map { $0 + 1 })

        // Send All goes by the same rule, and the same ones keep their date.
        rig.pass(2.5)
        rig.syncer.sendAllSettings()
        settleMainQueue()
        XCTAssertEqual(calsAsked, before.map { $0 + 2 })
        answers(mag: 7, gyro: 8)
        XCTAssertEqual(rig.store.calibrations(of: unit).mag, kept.mag)
        XCTAssertEqual(rig.store.calibrations(of: unit).sensor, kept.sensor)
        XCTAssertEqual(calsSent, [[], []])
    }

    func testABoardWithNoneIsSentThePhonesCopiesOnce() {
        rig.store.saveMagCal(magCal(x: 1), for: unit)
        rig.store.saveSensorCal(sensorCal(x: 4), for: unit)
        rig.rocket()
        rig.connectAndReport()
        answers(mag: nil, gyro: nil)
        XCTAssertEqual(calsSent, [[1], [4]])
        XCTAssertEqual(calAdvisories, [.sent, .sent])

        // The answer to a read that was asked before they went out.
        answers(mag: nil, gyro: nil)
        XCTAssertEqual(calsSent, [[1], [4]])
        // The board says what it has now.
        answers(mag: 1, gyro: 4)
        XCTAssertEqual(calAdvisories, [.sent, .sent])
        XCTAssertEqual(rig.store.calibrations(of: unit).mag, magCal(x: 1))
        XCTAssertEqual(rig.store.calibrations(of: unit).sensor, sensorCal(x: 4))

        // It is of this connection, and Send All finds that the board has them.
        rig.syncer.sendAllSettings()
        settleMainQueue()
        answers(mag: 1, gyro: 4)
        XCTAssertEqual(calsSent, [[1], [4]])
        XCTAssertEqual(calAdvisories, [.none, .none])
        rig.disconnect()
        XCTAssertEqual(calAdvisories, [.none, .none])
    }

    /// With the flight computer off it would never be asked.
    func testABoardThatIsOffIsAskedOnceItRuns() {
        rig.store.saveMagCal(magCal(x: 1), for: unit)
        rig.rocket()
        rig.connect()
        rig.power(.off)
        rig.identify()
        rig.report("config_pyro")
        XCTAssertTrue(rig.syncer.isMatched)
        let before = calsAsked
        rig.power(.on)
        XCTAssertGreaterThan(calsAsked[0], before[0])
        XCTAssertEqual(calsSent, [[], []])
        answers(mag: nil, gyro: nil)
        XCTAssertEqual(calsSent, [[1], []])
        XCTAssertEqual(calAdvisories, [.sent, .missing])
    }

    /// The copy stays, for the day the board has none.
    func testABoardThatDoesNotAnswerIsSentNothing() {
        rig.store.saveMagCal(magCal(x: 1), for: unit)
        rig.store.saveSensorCal(sensorCal(x: 4), for: unit)
        rig.rocket()
        rig.connectAndReport()
        rig.pass(60)
        XCTAssertEqual(calsSent, [[], []])
        XCTAssertEqual(rig.store.calibrations(of: unit).mag, magCal(x: 1))
        XCTAssertEqual(rig.store.calibrations(of: unit).sensor, sensorCal(x: 4))
        XCTAssertEqual(calAdvisories, [.none, .none])
    }

    /// A rocket update holds the settings back, or a file is on its way: the
    /// board is asked again after that.
    func testWhatTheBoardCannotBeSentNowGoesOutLater() {
        rig.store.saveMagCal(magCal(x: 1), for: unit)
        rig.rocket()
        rig.connectAndReport()
        let before = calsAsked
        rig.held = true
        rig.syncer.refresh()
        settleMainQueue()
        answers(mag: nil, gyro: nil)
        XCTAssertEqual(calsSent, [[], []])
        XCTAssertEqual(rig.syncer.magCalAdvisory, .none, "it says nothing it has not done")
        XCTAssertEqual(calsAsked, before)
        rig.held = false
        rig.syncer.refresh()
        settleMainQueue()
        XCTAssertEqual(calsAsked, before.map { $0 + 1 })
        answers(mag: nil, gyro: nil)
        XCTAssertEqual(calsSent, [[1], []])
        XCTAssertEqual(rig.syncer.magCalAdvisory, .sent)
    }

    /// The tools of another board were opened before this one had answered.
    func testABoardLetGoOfBeforeItAnsweredIsAskedAgain() {
        rig.store.saveMagCal(magCal(x: 1), for: unit)
        rig.rocket()
        rig.connectAndReport()
        let before = calsAsked
        rig.syncer.detach()
        answers(mag: nil, gyro: nil)
        rig.syncer.attach(device: rig.device, store: rig.store)
        settleMainQueue()
        XCTAssertEqual(calsAsked, before.map { $0 + 1 })
        XCTAssertEqual(calsSent, [[], []], "what it said before is no answer to this")
        answers(mag: nil, gyro: 8)
        XCTAssertEqual(calsSent, [[1], []])

        // Answered, it is not.
        rig.syncer.detach()
        rig.syncer.attach(device: rig.device, store: rig.store)
        settleMainQueue()
        XCTAssertEqual(calsAsked, before.map { $0 + 1 })
        XCTAssertEqual(calsSent, [[1], []])
    }

    func testACalibrationMadeOnABoardInNoRocketStaysTheBoards() {
        connect()
        rig.report("config_pyro")
        XCTAssertEqual(state, .needsRocket(nil))
        rig.store.saveMagCal(magCal(x: 1), for: unit)
        settleMainQueue()
        XCTAssertEqual(state, .needsRocket(nil), "a record of its own puts it in no rocket")
        let before = calsAsked
        rig.rocket()
        XCTAssertEqual(calsAsked, before.map { $0 + 1 })
        answers(mag: 1, gyro: nil)
        XCTAssertEqual(calsSent, [[], []])
        XCTAssertEqual(rig.store.calibrations(of: unit).mag, magCal(x: 1))
    }

    /// Neither side may have any. What the board says later, while one is
    /// made, is no answer to that question: its screen saves it.
    func testABoardWithNoCalibrationsIsSaidToHaveNone() {
        rig.rocket()
        rig.connectAndReport()
        XCTAssertEqual(calAdvisories, [.none, .none], "asked, not answered")
        answers(mag: nil, gyro: nil)
        XCTAssertEqual(calAdvisories, [.missing, .missing])
        answers(mag: 7, gyro: 8)
        XCTAssertEqual(calAdvisories, [.missing, .missing])
        XCTAssertNil(rig.store.calibrations(of: unit).mag)
        XCTAssertNil(rig.store.calibrations(of: unit).sensor)
        XCTAssertEqual(calsSent, [[], []])

        rig.store.saveMagCal(magCal(x: 7), for: unit)
        settleMainQueue()
        XCTAssertEqual(calAdvisories, [.none, .missing])
        rig.store.saveSensorCal(sensorCal(x: 8), for: unit)
        settleMainQueue()
        XCTAssertEqual(calAdvisories, [.none, .none])
    }

    /// The calibration screen saves the one it made, with its rocket: the
    /// syncer is not to come first.
    func testAMagCalBeingMadeIsLeftToItsScreen() {
        rig.rocket()
        rig.connectAndReport()
        for subType: MagCalSubType in [.sampling, .review, .applied] {
            rig.device.magCalStatus = magStatus(subType, x: 7)
            settleMainQueue()
        }
        XCTAssertNil(rig.store.calibrations(of: unit).mag)
    }

    /// No file can hold such a number. The board has one all the same, so it
    /// is sent none.
    func testACalibrationThatIsNotFiniteIsNotKeptAndNotReplaced() {
        rig.store.saveSensorCal(sensorCal(x: 4), for: unit)
        rig.rocket()
        rig.connectAndReport()
        rig.device.sensorCalStatus = SensorCalStatus(valid: true, gyroX: 8, gyroY: 4, gyroZ: -5,
                                                     hgX: 0.11, hgY: .infinity, hgZ: 9.7)
        settleMainQueue()
        XCTAssertEqual(rig.store.calibrations(of: unit).sensor, sensorCal(x: 4))
        XCTAssertEqual(calsSent, [[], []])
        XCTAssertEqual(rig.syncer.sensorCalAdvisory, .none)
    }

    // MARK: - The active rocket

    /// The rocket of the board connected last. A board in no rocket suspends
    /// it, and leaving brings it back, also when the app was closed meanwhile.
    func testTheActiveRocketIsBackWhenABoardInNoRocketLeaves() {
        let atlas = rig.store.addRocket(name: "Atlas").id
        rig.store.setActive(atlas)
        rig.connectAndReport()
        XCTAssertEqual(state, .needsRocket(nil))
        XCTAssertNil(rig.store.activeId)
        rig.disconnect()
        XCTAssertEqual(rig.store.activeId, atlas)

        rig.connectAndReport()
        XCTAssertNil(rig.store.activeId)
        rig.openApp()
        XCTAssertEqual(rig.store.activeId, atlas)
        rig.connectAndReport()
        XCTAssertNil(rig.store.activeId)

        let borealis = rig.rocket("Borealis")
        XCTAssertEqual(rig.store.activeId, borealis)
        rig.disconnect()
        XCTAssertEqual(rig.store.activeId, borealis)
        rig.openApp()
        XCTAssertEqual(rig.store.activeId, borealis)
    }

    // MARK: - Two flight computers

    /// Both connected directly: the one the syncer is attached to is read and
    /// sent. The other waits, and is next when it is attached.
    func testOnlyTheAttachedBoardIsReadAndSent() {
        let id = rig.rocket(own: all, delivered: true)
        rig.store.moveBoard("OTHER", to: id)
        rig.store.delivered(all, to: "OTHER")
        rig.connectAndReport()
        answers(mag: nil, gyro: nil)
        let other = BLEDevice(peripheral: nil, name: "TR-R-Other")
        other.nowProvider = { [rig = rig!] in rig.now }
        func otherTakesWrites() {
            while other.settingsLink.taken < other.settingsLink.writes {
                rig.pass(1.25)
                other.receive(BoardPower.on.rawValue)
                settleMainQueue()
            }
        }
        var sentToOther: [ConfigGroup] = []
        other.commandTap = { command, _ in ConfigGroup.ofCommand[command].map { sentToOther.append($0) } }
        XCTAssertEqual(rig.syncer.state(of: other), .idle)
        other.isConnected = true
        other.receive(BoardPower.on.rawValue)
        other.receive(report: "config", ["kp": 0.9])
        other.receive(report: "config_pyro")
        other.receive(report: "config_identity", ["uid": "OTHER"])
        settleMainQueue()

        XCTAssertTrue(rig.syncer.isAttached(rig.device))
        XCTAssertTrue(rig.syncer.isMatched(rig.device))
        XCTAssertTrue(rig.syncer.canTakeSettings(rig.device))
        XCTAssertFalse(rig.syncer.isAttached(other))
        XCTAssertFalse(rig.syncer.isMatched(other))
        XCTAssertFalse(rig.syncer.canTakeSettings(other))
        XCTAssertEqual(rig.syncer.state(of: other), .otherBoard("Board A"))
        XCTAssertEqual(rig.syncer.waitingText(for: other),
                       "Not synced while Board A is. Tap this board's rocket on the dashboard to sync it.")
        XCTAssertEqual(rig.settings.pidKp, 0.12)

        rig.edit { $0.imuRateHz = 960 }
        rig.takeWrites()
        XCTAssertEqual(rig.sent, [.imuRate])
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(sentToOther, [])
        XCTAssertEqual(rig.store.owed(to: "OTHER"), [.imuRate])

        rig.syncer.attach(device: other, store: rig.store)
        settleMainQueue()
        otherTakesWrites()
        XCTAssertEqual(rig.syncer.state(of: other), .synced)
        XCTAssertTrue(rig.syncer.isMatched(other))
        XCTAssertEqual(sentToOther, [.imuRate])
        XCTAssertEqual(rig.settings.pidKp, 0.9, "changed on that board since")
        XCTAssertFalse(rig.syncer.isMatched(rig.device))
        XCTAssertEqual(rig.syncer.state(of: rig.device), .otherBoard("Board A"))
        XCTAssertEqual(rig.owed, [.pid], "and so owed to this one")

        // Back to the first, on the link it still has.
        rig.syncer.attach(device: rig.device, store: rig.store)
        settleMainQueue()
        rig.takeWrites()
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.sent, [.imuRate, .pid], "what this link has seen is not sent again")
        XCTAssertEqual(rig.settings.pidKp, 0.9)
        XCTAssertEqual(rig.payloads(of: 61).count, 2, "nor is it asked for its calibration again")

        rig.device.isConnected = false
        XCTAssertFalse(rig.syncer.canTakeSettings(rig.device))
    }

    /// The one that is not synced names the one that is, as My Devices has it:
    /// a new name waits there until the board has taken it.
    func testABoardThatIsNotSyncedNamesTheOneThatIs() {
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: rig.defaults))
        func connected(_ name: String) -> BLEDevice {
            let link = UUID(), device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
            fleet.linkDidConnect(device, link: link, name: name)
            return device
        }
        let synced = connected("TR-R-Ab12"), other = connected("TR-R-Other")
        XCTAssertEqual(rig.syncer.state(of: other), .reading, "none is synced")
        rig.syncer.attach(device: synced, store: rig.store)
        XCTAssertEqual(rig.syncer.state(of: other), .otherBoard("TR-R-Ab12"), "it has not said which board it is")
        synced.receive(report: "config_identity", ["uid": "BOARD0001", "un": "Bench 2"])
        XCTAssertEqual(rig.syncer.state(of: other), .otherBoard("Bench 2"))
        XCTAssertEqual(rig.syncer.state(of: other, in: UUID()), .otherBoard("Bench 2"), "on a checklist, too")
        fleet.knownDevices.setName("Bench 3", for: "BOARD0001", pusher: nil)
        XCTAssertEqual(rig.syncer.state(of: other), .otherBoard("Bench 3"))
        XCTAssertEqual(rig.syncer.state(of: synced), .reading)

        let station = connected("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        XCTAssertEqual(rig.syncer.state(of: station), .idle)
        other.isConnected = false
        XCTAssertEqual(rig.syncer.state(of: other), .idle)
        rig.syncer.detach()
        XCTAssertEqual(rig.syncer.state(of: synced), .reading)
        fleet.disconnectAll()
    }

    func testTheTextOfEveryState() {
        let texts: [(ActiveRocketSyncer.SyncState, String?)] = [
            (.idle, nil),
            (.reading, "Reading this board's settings..."),
            (.otherBoard("Bench 2"),
             "Not synced while Bench 2 is. Tap this board's rocket on the dashboard to sync it."),
            (.needsRocket(nil), "Not in a rocket. Choose the rocket this board flies in"),
            (.needsRocket(.erased), "Not in a rocket. Choose the rocket this board flies in"),
            (.needsRocket(.differed), "Not in a rocket. Choose the rocket this board flies in"),
            (.waitingForPower([.pid, .pyro]), "Power on the flight computer to send: PID gains, Pyro."),
            (.waitingForPower([]), "Power on the flight computer to check its settings."),
            (.waitingInFlight([.imuOrient]), "Not sent in flight: IMU mounting."),
            (.waitingForDownload([.camera, .pyro]), "Not sent during a file download: Camera, Pyro."),
            (.sending([.camera, .antennaOffset]),
             "Sending the rocket's settings to this board: Camera, GNSS antenna offset..."),
            (.confirmingPyro, "Waiting for the flight computer to confirm: Pyro."),
            (.synced, "This board has the rocket's settings"),
            (.failed("The reason."), "The reason."),
        ]
        for (state, text) in texts { XCTAssertEqual(state.text, text) }
        // What a board that is not synced has is not known either.
        let reading = SyncStatusRow(state: .reading).look, other = SyncStatusRow(state: .otherBoard("Bench 2")).look
        XCTAssertEqual(other.color, reading.color)
        XCTAssertEqual(other.icon, reading.icon)
    }

    func testTheReasonsAndTheLinesBesideTheState() {
        XCTAssertEqual(ActiveRocketSyncer.heldText,
                       "Settings not sent: the firmware update has not finished. Finish it in Settings > Firmware.")
        XCTAssertEqual(PyroTriggerRule.notSentText(channel: 3),
                       "Pyro settings not sent: channel 3's trigger is outside what the rocket accepts. "
                       + "Change it in the rocket's settings.")
        XCTAssertEqual(ActiveRocketSyncer.writeFailedText([.servo, .rollProfile]),
                       "The board did not take: Servo, Roll profile. They are sent again at the next connect, "
                       + "or with Send All Settings to Board.")
        XCTAssertEqual(ActiveRocketSyncer.readText([.imuRate, .gnssLog], first: false, rocket: "Atlas"),
                       "Rocket updated from this board: IMU rate, GNSS log")
        XCTAssertEqual(ActiveRocketSyncer.readText([.imuRate, .gnssLog], first: true, rocket: "Atlas"),
                       "Read this board's settings into Atlas")
        XCTAssertEqual(ActiveRocketSyncer.sentText([.flightStabilization, .finLayout]),
                       "Sent the rocket's settings to this board: Flight stabilization, Fin layout.")
        XCTAssertEqual(ActiveRocketSyncer.unreportedText(["Servo trim 2-4", "Camera"]),
                       "This board doesn't report them: Servo trim 2-4, Camera")
    }

    /// One state at a time: the first that applies, in this order.
    func testWhichStateIsShownWhenSeveralApply() {
        rig.rocket {
            $0.pidKp = 0.2
            $0.antennaOffset = AntennaOffset(known: true, xMm: 2001, yMm: 0, zMm: 0)
            $0.pyro3Enabled = true
            $0.pyro3TriggerMode = 1       // altitude on descent
            $0.pyro3TriggerValue = 10     // under the 30 m the rocket accepts
        }
        rig.connect(answersWrites: false)
        rig.identify()
        XCTAssertEqual(state, .reading, "no report yet")
        rig.report("config")
        XCTAssertEqual(state, .failed(PyroTriggerRule.notSentText(channel: 3)), "the user can change it at any time")
        rig.edit { $0.pyro3TriggerValue = 100; $0.pidKp = -1 }
        XCTAssertEqual(state, .failed("PID gains not sent: Kp, Ki and Kd can't be below 0. "
                                      + "Change it in the rocket's settings."), "in the order of the settings")
        rig.edit { $0.pidKp = 0.2 }
        XCTAssertEqual(state, .failed(SettingsLimits.notSentText(.antennaOffset, rig.settings)!))
        rig.held = true
        rig.syncer.refresh()
        settleMainQueue()
        XCTAssertEqual(state, .failed(SettingsLimits.notSentText(.antennaOffset, rig.settings)!))
        rig.edit { $0.antennaXMm = 2000 }
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.heldText))
        rig.held = false
        rig.syncer.refresh()
        settleMainQueue()
        XCTAssertEqual(state, .reading, "no telemetry yet")

        let owed: [ConfigGroup] = [.pid, .antennaOffset, .pyro]
        rig.power(.off)
        XCTAssertEqual(state, .waitingForPower(owed))
        rig.power(.starting)
        XCTAssertEqual(state, .waitingForPower(owed))
        rig.power(.inFlight)
        rig.device.isDownloading = true
        settleMainQueue()
        XCTAssertEqual(state, .waitingInFlight(owed))
        rig.power(.on)
        XCTAssertEqual(state, .waitingForDownload(owed))
        rig.device.isDownloading = false
        settleMainQueue()
        XCTAssertEqual(state, .reading, "the flight computer has yet to answer")
        rig.report("config_pyro")
        XCTAssertEqual(state, .sending(owed))
        XCTAssertEqual(rig.sent, owed)

        rig.answer(failing: [.pid])
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        rig.takeWrites()
        rig.power(.inFlight)
        XCTAssertEqual(state, .waitingInFlight([.pid, .pyro]))
        rig.power(.on)
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        rig.edit { $0.pidKp = 0.3 }
        XCTAssertEqual(state, .sending([.pid, .pyro]))
        rig.answerAndTakeWrites()
        XCTAssertEqual(state, .confirmingPyro)
        rig.report("config_pyro", ["p3e": true, "p3m": 1, "p3v": 100])
        XCTAssertEqual(state, .synced)

        // The board is owed nothing now, so nothing is in the way.
        rig.held = true
        rig.device.isDownloading = true
        for power in [BoardPower.on, .off, .inFlight, .stale] {
            rig.power(power)
            XCTAssertEqual(state, .synced, "\(power)")
        }
        rig.disconnect()
        XCTAssertEqual(state, .idle)
    }

    /// The sync runs at every telemetry frame. One that shows nothing new draws
    /// no screen again and writes nothing to disk.
    func testATelemetryFrameThatShowsNothingNewChangesNothing() throws {
        let boards = rig.directory.appendingPathComponent("Boards.json")
        func check(_ expected: ActiveRocketSyncer.SyncState, line: UInt = #line) throws {
            settleMainQueue()
            XCTAssertEqual(state, expected, line: line)
            let onDisk = try Data(contentsOf: boards)
            try FileManager.default.removeItem(at: boards)
            var published = 0
            let changes = rig.syncer.objectWillChange.merge(with: rig.store.objectWillChange).sink { published += 1 }
            rig.pass(1, every: 0.1)
            changes.cancel()
            XCTAssertEqual(published, 0, "\(expected)", line: line)
            XCTAssertFalse(FileManager.default.fileExists(atPath: boards.path), "\(expected)", line: line)
            try onDisk.write(to: boards)
        }
        rig.rocket(own: all, delivered: true)
        rig.connect(answersWrites: false)
        rig.power(.off)
        rig.identify()
        rig.report("config")
        try check(.waitingForPower([]))
        rig.power(.on)
        try check(.reading)
        rig.reportAll()
        rig.answerAndTakeWrites()
        try check(.synced)
        rig.edit { $0.pyro1Enabled = true; $0.pidKp = -1 }
        try check(.failed(SettingsLimits.notSentText(.pid, rig.settings)!))
        rig.edit { $0.pidKp = 0.2 }
        try check(.sending([.pid, .pyro]))
        rig.answerAndTakeWrites()
        try check(.confirmingPyro)
        rig.store.unassignBoard(unit)
        try check(.needsRocket(nil))
    }

    /// For the length of the connection, while the board stays in one rocket.
    func testWhatWasReadAndSentIsSaidForTheConnection() {
        rig.rocket("Atlas", own: all, delivered: true)
        rig.edit { $0.pidKp = 0.2 }
        rig.connectAndReport(["config": ["irate": 960]])
        rig.report("config_region")
        rig.takeWrites()
        XCTAssertEqual(rig.syncer.readGroups, [.imuRate])
        XCTAssertFalse(rig.syncer.isFirstRead)
        XCTAssertEqual(rig.syncer.sentGroups, [.pid])
        rig.edit { $0.cameraType = 1 }
        rig.takeWrites()
        rig.report("config", ["irate": 960, "glog": 1])
        XCTAssertEqual(rig.syncer.readGroups, [.imuRate, .gnssLog])
        XCTAssertEqual(rig.syncer.sentGroups, [.pid, .camera])

        rig.rocket("Borealis")
        XCTAssertEqual(rig.syncer.readGroups, ConfigGroup.allCases)
        XCTAssertTrue(rig.syncer.isFirstRead)
        XCTAssertEqual(rig.syncer.sentGroups, [])
        rig.disconnect()
        XCTAssertEqual(rig.syncer.readGroups, [])
        rig.connectAndReport(["config": ["kp": 0.2, "irate": 960, "glog": 1], "config_pyro": ["camt": 1]])
        XCTAssertEqual(rig.syncer.readGroups, [], "nothing new in it")
        XCTAssertFalse(rig.syncer.isFirstRead)
        XCTAssertEqual(rig.syncer.sentGroups, [])
    }

    /// Of a value the rocket would refuse the state says that it is not sent. The
    /// one before it is not said to be sent beside that, until it is put right.
    func testWhatTheRocketWouldRefuseIsNotSaidToBeSent() {
        rig.rocket {
            $0.imuRateHz = 960
            $0.pyro1Enabled = true
            $0.pyro1TriggerMode = PyroTriggerRule.modeAltitudeOnDescent
            $0.pyro1TriggerValue = 150
        }
        rig.connectAndReport()
        rig.takeWrites()
        rig.report("config_pyro", ["p1e": true, "p1m": 1, "p1v": 150.0])
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.syncer.sentGroups, [.imuRate, .pyro])
        rig.edit { $0.pyro1TriggerValue = 0 }
        XCTAssertEqual(state, .failed(PyroTriggerRule.notSentText(channel: 1)))
        XCTAssertEqual(rig.syncer.sentGroups, [.imuRate])
        rig.edit { $0.pyro1TriggerValue = 200 }
        XCTAssertEqual(state, .confirmingPyro)
        XCTAssertEqual(rig.syncer.sentGroups, [.imuRate, .pyro])
    }

    /// A rocket that owns only what a Beetle does not have is read for all the
    /// Beetle has: its first read all the same.
    func testTheFirstReadOfABeetleInARocketWithFinsOnly() {
        rig.rocket { $0.pidKp = 0.2 }
        rig.connect()
        rig.power(.on)
        rig.report("config")
        rig.report("config_pyro")
        rig.report("config_identity", ["uid": unit, "fw": "f204e64-m2+20261201-1000"])
        rig.report("imu_orient")
        XCTAssertEqual(rig.syncer.readGroups, [.imuOrient, .imuRate, .gnssLog, .pyro])
        XCTAssertTrue(rig.syncer.isFirstRead)
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(rig.owned, [.pid, .imuOrient, .imuRate, .gnssLog, .pyro])
    }
}
