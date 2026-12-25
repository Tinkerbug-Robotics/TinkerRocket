import Combine
import XCTest
@testable import TinkerRocketApp

/// When a setting counts as the board's: the out computer acknowledges a write
/// at once, and hands the flight computer about one command a second out of its
/// memory, which a pulled battery empties (SettingsLink). What the shared cases
/// do not play of it: the other commands that wait in the same memory, or go
/// before what waits there; several writes of a group, of which one fails; a
/// pyro config that never arrives; a simulated flight; telemetry at another
/// rate; a link that drops while another board is worked on; and the end of a
/// firmware update.
@MainActor
final class SettingsTakenTests: XCTestCase {

    private var rig: BoardRig!
    private var state: ActiveRocketSyncer.SyncState { rig.syncer.syncState }

    override func setUp() async throws { rig = BoardRig() }
    override func tearDown() async throws { rig = nil }

    /// Connects with the flight computer running, and writes nothing by itself:
    /// a test that counts the board's time makes every write. The board
    /// acknowledges each at once.
    private func connect() {
        rig.connect()
        rig.device.readsCalibration = false
        rig.device.settingsLink.calibrationsSynced = true
        rig.power(.on)
        rig.identify()
    }

    private func report() {
        rig.device.receive(report: "config")
        rig.report("config_pyro")
    }

    // MARK: - Every command takes its time

    /// Settings or not, and whichever screen sent it: they wait in the same
    /// memory.
    func testACommandTheFlightComputerGetsTakesTimeBeforeTheSettings() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        rig.device.sendMagCalRead()
        rig.device.sendSensorCalRead()
        report()
        XCTAssertEqual(rig.commands.map(\.command), [61, 63, 13])
        rig.pass(2.5)
        XCTAssertEqual(rig.owed, [.pid])
        XCTAssertEqual(state, .sending([.pid]))
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(state, .synced)
    }

    /// The time, the radio and the question for the readback are its own.
    func testACommandTheOutComputerKeepsTakesNone() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        rig.device.sendTimeSync()
        rig.device.requestConfig()
        rig.device.sendRawCommand(10, payload: Data(count: 11))
        report()
        XCTAssertEqual(rig.commands.map(\.command), [9, 20, 10, 13])
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [])
    }

    /// The app's own list of those says nothing of a command nobody put on it.
    func testAnyOtherCommandCounts() {
        XCTAssertTrue(SettingsLink.keptByOutComputer.isDisjoint(with: ConfigGroup.ofCommand.keys))
        var link = SettingsLink()
        link.noteWrite(200)
        XCTAssertEqual(link.writes, 1)
        for command in SettingsLink.keptByOutComputer { link.noteWrite(command) }
        XCTAssertEqual(link.writes, 1)
    }

    /// The board answers in order and does not say which write it means, so an
    /// answer is counted for the write it is for.
    func testAnAnswerCountsForItsOwnWrite() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        rig.device.tapAnswersWrites = false
        rig.device.requestConfig()
        report()
        rig.device.sendTimeSync()
        XCTAssertEqual(rig.commands.map(\.command), [20, 13, 9])
        rig.device.commandWriteAnswered()
        XCTAssertEqual(rig.device.settingsLink.acknowledged, 0)
        rig.pass(5)
        XCTAssertEqual(rig.owed, [.pid])
        rig.device.commandWriteAnswered(failed: true)
        rig.device.commandWriteAnswered()
        settleMainQueue()
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        rig.device.commandWriteAnswered()
        XCTAssertEqual(rig.device.settingsLink.acknowledged, 1, "nothing was left to answer")
    }

    /// A question the app asks the board is no command to the flight computer:
    /// asked while settings are on their way, it holds none of them up.
    func testTheQuestionForThePyroReportTakesNoTime() {
        rig.rocket(own: [.pyro])
        connect()
        report()
        rig.pass(1.25)
        XCTAssertEqual(rig.timesAsked, 1)
        rig.edit { $0.pidKp = 0.2 }
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [.pyro])
    }

    // MARK: - Commands that do not wait their turn

    /// The servo test sends the angles at every half degree of a slider, and
    /// the out computer keeps only the newest of those that wait. So however
    /// many there were, the setting after them waits for two: the one on its
    /// way and the one waiting.
    func testAServoTestHoldsUpTheNextSettingForTwoCommands() {
        rig.rocket(own: [.servo, .pyro], delivered: true)
        connect()
        rig.reportAll()
        XCTAssertEqual(state, .synced)
        for i in 0..<240 {
            rig.device.sendServoTestAngles([Double(i) / 4, 0, 0, 0])
            if i % 6 == 5 { rig.pass(0.1, every: 0.1) }
        }
        XCTAssertEqual(rig.payloads(of: 24).count, 240)
        rig.edit { $0.servoBias1 = 17 }
        rig.pass(2.5, every: 0.1)
        XCTAssertEqual(rig.owed, [.servo], "two of them come first")
        rig.pass(1.3, every: 0.1)
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(state, .synced)
    }

    /// It is the same for what a connection leaves open, and for the pyro
    /// config: asked for its report as soon as it can have been taken.
    func testAServoTestLeavesNoMoreThanTwoCommandsOpen() {
        rig.rocket(own: [.servo, .pyro], delivered: true)
        connect()
        rig.reportAll()
        for i in 0..<240 { rig.device.sendServoTestAngles([Double(i) / 4, 0, 0, 0]) }
        rig.edit { $0.pyro1Enabled = true }
        rig.disconnect()

        connect()
        rig.reportAll()
        XCTAssertEqual(rig.sent, [.pyro])
        rig.pass(3.75)
        XCTAssertEqual(rig.timesAsked, 0, "two angles and the last connection's pyro config come first")
        rig.pass(1.25)
        XCTAssertEqual(rig.timesAsked, 1)
        rig.report("config_pyro", ["p1e": true])
        XCTAssertEqual(state, .synced)
    }

    /// The angles that follow once the first ones were taken wait again.
    func testAServoTestThatGoesOnTakesTimeAgain() {
        rig.rocket(own: [.servo], delivered: true)
        connect()
        rig.reportAll()
        for _ in 0..<3 {
            for i in 0..<10 { rig.device.sendServoTestAngles([Double(i), 0, 0, 0]) }
            settleMainQueue()
            rig.pass(2.5)
            XCTAssertEqual(rig.device.settingsLink.taken, rig.device.settingsLink.writes)
        }
        XCTAssertEqual(rig.device.settingsLink.writes, 6)
    }

    /// The out computer hands on a continuity or a fire test before everything
    /// that waits. So the settings before it take that much longer.
    func testAPyroTestGoesBeforeTheSettingsThatWait() {
        rig.rocket { $0.pidKp = 0.2; $0.finReverse[1] = true; $0.imuRateHz = 960 }
        connect()
        report()
        XCTAssertEqual(rig.sent, [.pid, .finLayout, .imuRate])
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [.finLayout, .imuRate])
        for channel in UInt8(1)...3 { rig.device.sendPyroContTest(channel: channel) }
        rig.device.sendPyroFire(channel: 4)
        rig.pass(5)
        XCTAssertEqual(rig.owed, [.finLayout, .imuRate], "the four tests come first")
        XCTAssertEqual(state, .sending([.finLayout, .imuRate]))
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [.imuRate])
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(state, .synced)
    }

    /// Switched off before that, the board is still owed what it lost.
    func testWhatAPyroTestHeldUpIsStillOwedWhenThePowerGoesOff() {
        rig.rocket { $0.pidKp = 0.2; $0.finReverse[1] = true; $0.imuRateHz = 960 }
        connect()
        report()
        for channel in UInt8(1)...4 { rig.device.sendPyroContTest(channel: channel) }
        rig.pass(3.75)
        rig.power(.off)
        rig.disconnect()
        XCTAssertEqual(rig.owed, [.pid, .finLayout, .imuRate])
        connect()
        report()
        XCTAssertEqual(rig.sent, [.pid, .finLayout, .imuRate])
        XCTAssertEqual(rig.settings.imuRateHz, 960)
    }

    /// It holds up the pyro config the same way: a report that comes before
    /// that can have been taken says nothing of it. And the board answers the
    /// writes in the order they were made.
    func testAPyroTestHoldsUpThePyroConfigAndTakesNoAnswerOfASetting() {
        rig.rocket(own: [.pyro]) { $0.pidKp = 0.2 }
        connect()
        rig.device.tapAnswersWrites = false
        report()
        XCTAssertEqual(rig.sent, [.pid, .pyro])
        rig.device.sendPyroContTest(channel: 1)
        rig.device.commandWriteAnswered()
        rig.device.commandWriteAnswered()
        rig.device.commandWriteAnswered(failed: true)
        settleMainQueue()
        XCTAssertEqual(state, .sending([.pid, .pyro]), "the test failed, not a setting")
        rig.pass(2.5)
        XCTAssertEqual(rig.owed, [.pyro])
        rig.report("config_pyro")
        XCTAssertEqual(state, .confirmingPyro, "it may be from before the config was taken")
        XCTAssertEqual(rig.timesAsked, 0)
        rig.pass(1.25)
        XCTAssertEqual(rig.timesAsked, 1)
        rig.report("config_pyro")
        XCTAssertEqual(state, .synced)
    }

    // MARK: - A write that fails

    /// The board has what it was sent before that, not what it reported at the
    /// connect. Put in another rocket, that is what is read, and sent again: the
    /// write that failed may have got there all the same.
    func testAfterAFailedWriteTheValueBeforeItIsTheBoards() {
        rig.rocket("Atlas", own: [.pid], delivered: true)
        connect()
        report()
        rig.edit { $0.pidKp = 0.55 }
        rig.pass(1.25)
        XCTAssertEqual(state, .synced)
        failTheNextWrite { $0.pidKp = 0.77 }
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        XCTAssertEqual(rig.settings.pidKp, 0.77)

        rig.rocket("Borealis")
        XCTAssertEqual(rig.settings.pidKp, 0.55)
        XCTAssertEqual(rig.owed, [.pid])
        XCTAssertEqual(rig.payloads(of: 13).count, 3)
        XCTAssertEqual(rig.payloads(of: 13).last, rig.payloads(of: 13).first)
        rig.answerAndTakeWrites()
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(state, .synced)
    }

    /// Not taken yet, it is just the same.
    func testAfterAFailedWriteTheValueBeforeItIsOwedUntilItIsTaken() {
        rig.rocket("Atlas", own: [.pid], delivered: true)
        connect()
        report()
        rig.edit { $0.pidKp = 0.55 }
        failTheNextWrite { $0.pidKp = 0.77 }
        rig.rocket("Borealis")
        XCTAssertEqual(rig.settings.pidKp, 0.55)
        XCTAssertEqual(rig.owed, [.pid])
        rig.answerAndTakeWrites()
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(rig.payloads(of: 13).last, rig.payloads(of: 13).first)
    }

    /// Two on their way, and both fail.
    func testAfterTwoFailedWritesTheValueBeforeThemIsTheBoards() {
        rig.rocket("Atlas", own: [.pid], delivered: true)
        connect()
        report()
        rig.edit { $0.pidKp = 0.55 }
        rig.pass(1.25)
        rig.device.tapAnswersWrites = false
        rig.edit { $0.pidKp = 0.66 }
        rig.edit { $0.pidKp = 0.77 }
        XCTAssertEqual(rig.payloads(of: 13).count, 3)
        rig.device.commandWriteAnswered(failed: true)
        rig.device.commandWriteAnswered(failed: true)
        settleMainQueue()
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        rig.rocket("Borealis")
        XCTAssertEqual(rig.settings.pidKp, 0.55)
    }

    /// The first of two fails, and the board has the second.
    func testAWriteThatFailsSaysNothingOfTheOneAfterIt() {
        rig.rocket("Atlas", own: [.pid], delivered: true)
        connect()
        report()
        rig.device.tapAnswersWrites = false
        rig.edit { $0.pidKp = 0.66 }
        rig.edit { $0.pidKp = 0.77 }
        rig.device.commandWriteAnswered(failed: true)
        rig.device.commandWriteAnswered()
        settleMainQueue()
        XCTAssertEqual(state, .sending([.pid]))
        rig.takeWrites()
        XCTAssertEqual(state, .synced)
        rig.rocket("Borealis")
        XCTAssertEqual(rig.settings.pidKp, 0.77)
    }

    /// The link drops: the value before the failed one may still be handed on.
    func testTheValueBeforeAFailedWriteIsLeftOpen() {
        rig.rocket("Atlas", own: [.pid], delivered: true)
        connect()
        report()
        rig.edit { $0.pidKp = 0.55 }
        failTheNextWrite { $0.pidKp = 0.77 }
        rig.disconnect()
        rig.rocket("Borealis")

        connect()
        report()
        XCTAssertEqual(rig.settings.pidKp, 0.55)
        XCTAssertEqual(rig.owed, [.pid])
    }

    /// The write that failed may have got there all the same. A rocket that has
    /// read the settings from before it sends them again: a report of the
    /// factory settings it carried changes nothing, and is no sign that the
    /// flight computer was erased.
    func testWhatIsReadAfterAWriteThatFailedIsSentToTheBoard() {
        rig.rocket("Atlas", own: [.flightStabilization], delivered: true) { $0.pnNavGain = 3 }
        connect()
        rig.device.receive(report: "config")
        rig.report("config_pyro", ["fnv": false])
        rig.report("config_guid", ["gng": 3.0])
        XCTAssertEqual(state, .synced)
        failTheNextWrite { $0.pnNavGain = 5 }

        rig.rocket("Borealis")
        XCTAssertEqual(rig.settings.pnNavGain, 3)
        XCTAssertEqual(rig.owed, [.flightStabilization])
        rig.report("config_guid", ["gng": 5.0])
        XCTAssertEqual(state, .sending([.flightStabilization]))
        XCTAssertEqual(rig.settings.pnNavGain, 3)
        rig.device.commandWriteAnswered()
        // The one that failed used up its time, too.
        rig.pass(2.5)
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.owed, [])
    }

    /// Not even the flight computer's own report confirms a pyro config whose
    /// write failed. It is written again at Send All, or at the next connect.
    func testAReportDoesNotConfirmAPyroConfigWhoseWriteFailed() {
        rig.rocket(own: [.pyro], delivered: true)
        connect()
        report()
        rig.edit { $0.pyro2Enabled = true }
        rig.pass(1.25)
        rig.report("config_pyro", ["p2e": true])
        XCTAssertEqual(state, .synced)
        failTheNextWrite { $0.pyro1Enabled = true }
        rig.pass(2.5)
        rig.report("config_pyro", ["p1e": true, "p2e": true])
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pyro])))
        XCTAssertEqual(rig.owed, [.pyro])
    }

    private func failTheNextWrite(_ edit: (inout RocketProfile) -> Void) {
        rig.device.tapAnswersWrites = false
        rig.edit(edit)
        rig.device.commandWriteAnswered(failed: true)
        settleMainQueue()
    }

    // MARK: - A pyro config that does not arrive

    /// The out computer acknowledges a write also when it has no room left for
    /// it. The flight computer then goes on reporting the channels it had. It is
    /// asked for half a minute, and then sent the config again.
    func testAPyroConfigTheFlightComputerNeverGotIsWrittenAgain() {
        for stored in [true, false] {
            rig = BoardRig()
            rig.rocket(own: [.pyro]) { $0.pyro1Enabled = true }
            connect()
            report()
            rig.pass(1.25)
            XCTAssertEqual(rig.timesAsked, 1)
            rig.report("config_pyro", ["fnv": stored])
            rig.pass(28.75)
            XCTAssertEqual(state, .confirmingPyro)
            XCTAssertEqual(rig.timesAsked, 6)
            XCTAssertEqual(rig.payloads(of: 34).count, 1)
            rig.pass(1.25)
            XCTAssertEqual(rig.payloads(of: 34).count, 2, "written again")
            XCTAssertEqual(rig.payloads(of: 34).last, rig.payloads(of: 34).first)
            rig.pass(1.25)
            XCTAssertEqual(rig.timesAsked, 7)
            rig.report("config_pyro", ["p1e": true])
            XCTAssertEqual(state, .synced)
            rig.pass(60)
            XCTAssertEqual(rig.payloads(of: 34).count, 2)
        }
    }

    /// A write can wait behind more commands than the app knows of: those of
    /// another phone, or its own from before it was closed. It is late then, not
    /// lost.
    func testAPyroConfigThatIsLateIsNotWrittenAgain() {
        rig.rocket(own: [.pyro]) { $0.pyro1Enabled = true }
        connect()
        report()
        rig.pass(1.25)
        for _ in 0..<18 {
            rig.report("config_pyro")
            XCTAssertEqual(state, .confirmingPyro)
            rig.pass(1.25)
        }
        rig.report("config_pyro", ["p1e": true])
        XCTAssertEqual(state, .synced)
        XCTAssertEqual(rig.payloads(of: 34).count, 1)
    }

    /// One that has not reported since, or whose out computer speaks for it, is
    /// only asked: the config may be there.
    func testAFlightComputerThatHasNotReportedSinceIsOnlyAsked() {
        rig.rocket(own: [.pyro]) { $0.pyro1Enabled = true }
        connect()
        report()
        rig.pass(1.25)
        rig.pass(60)
        XCTAssertEqual(rig.timesAsked, 13)
        rig.report("config_pyro", ["src": "oc", "fnv": nil])
        rig.pass(60)
        XCTAssertEqual(rig.timesAsked, 25)
        XCTAssertEqual(rig.payloads(of: 34).count, 1)
    }

    // MARK: - A simulated flight

    /// The flight computer goes on taking commands then, and ignores those it
    /// refuses in flight. So what was on its way at the liftoff is written
    /// again when the flight is over.
    func testWhatIsOnItsWayAtASimulatedLiftoffIsWrittenAgain() {
        rig.rocket(own: [.imuRate, .gnssLog, .pyro], delivered: true)
        connect()
        report()
        XCTAssertEqual(state, .synced)
        rig.edit { $0.imuRateHz = 3840 }
        rig.pass(1.25)
        XCTAssertEqual(state, .synced)
        rig.edit { $0.gnssLogSetting = RocketProfile.gnssLogReduced; $0.pyro1Enabled = true }
        rig.pass(1, every: 0.1)
        rig.power(.inSimulatedFlight)
        rig.pass(60)
        XCTAssertEqual(state, .waitingInFlight([.gnssLog, .pyro]))
        XCTAssertEqual(rig.sent, [.imuRate, .gnssLog, .pyro])

        rig.power(.on)
        XCTAssertEqual(rig.sent, [.imuRate, .gnssLog, .pyro, .gnssLog, .pyro], "what was taken before it is not")
        rig.pass(60)
        XCTAssertEqual(rig.owed, [.pyro])
        rig.report("config_pyro", ["p1e": true])
        XCTAssertEqual(state, .synced)
    }

    /// In a real one it takes none, and the out computer still has them.
    func testWhatIsOnItsWayAtALiftoffIsNotWrittenAgain() {
        rig.rocket(own: [.gnssLog], delivered: true)
        connect()
        report()
        rig.edit { $0.gnssLogSetting = RocketProfile.gnssLogReduced }
        rig.power(.inFlight)
        rig.pass(60)
        XCTAssertEqual(rig.owed, [.gnssLog])
        rig.power(.on)
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(rig.sent, [.gnssLog])
    }

    // MARK: - The board's time

    /// Counted by its telemetry frames, at whatever rate they come, one like
    /// the last too. From one to the next no more than 1.25 s: a longer gap
    /// says nothing of what the flight computer did in it.
    func testTimeIsCountedFromFrameToFrame() {
        for (period, needed) in [(0.1, 1.3), (0.5, 1.5), (1.25, 1.25), (2, 2), (30, 30)] {
            rig = BoardRig()
            rig.rocket { $0.pidKp = 0.2 }
            connect()
            report()
            rig.pass(needed - period, every: period)
            XCTAssertEqual(rig.owed, [.pid], "a frame every \(period) s")
            rig.pass(period, every: period)
            XCTAssertEqual(rig.owed, [], "a frame every \(period) s")
        }
    }

    /// So a frame after a long silence says that one command was taken, not all
    /// of those that waited.
    func testALongGapCountsForOneCommandOnly() {
        rig.rocket { $0.pidKp = 0.2; $0.cameraType = 1; $0.imuRateHz = 960 }
        connect()
        report()
        for owed: [ConfigGroup] in [[.camera, .imuRate], [.imuRate], []] {
            rig.pass(30, every: 30)
            XCTAssertEqual(rig.owed, owed)
        }
    }

    /// A command's time starts where the one before it ended, so what is left
    /// over of a frame's time is not lost.
    func testTheTimeLeftOverGoesToTheNextCommand() {
        rig.rocket { $0.pidKp = 0.2; $0.imuRateHz = 960 }
        connect()
        report()
        rig.pass(2, every: 1)
        XCTAssertEqual(rig.owed, [.imuRate])
        rig.pass(1, every: 1)
        XCTAssertEqual(rig.owed, [])
    }

    /// But not before the board has it.
    func testACommandsTimeDoesNotStartBeforeTheBoardHasIt() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        report()
        rig.pass(1, every: 1)
        rig.pass(0.9, silent: true)
        rig.edit { $0.imuRateHz = 960 }
        rig.pass(0.1)
        XCTAssertEqual(rig.owed, [.imuRate])
        rig.pass(1, every: 1)
        XCTAssertEqual(rig.owed, [.imuRate], "written 1.1 s ago")
        rig.pass(1, every: 1)
        XCTAssertEqual(rig.owed, [])
    }

    /// Between two good frames that come together, before the app has run.
    func testABadFrameBetweenTwoGoodOnesIsNotMissed() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        report()
        rig.pass(1.2, every: 0.1)
        rig.device.receive(BoardPower.off.rawValue)
        rig.device.receive(BoardPower.on.rawValue)
        settleMainQueue()
        rig.pass(1.2, every: 0.1)
        XCTAssertEqual(rig.owed, [.pid], "it may have lost its memory: counted anew")
        rig.pass(0.1)
        XCTAssertEqual(rig.owed, [])
    }

    /// All acknowledged, one taken, and then the board is not heard to run any
    /// more: the other two do not count, however long that lasts. They are sent
    /// again at the next connect.
    func testNothingMoreIsTakenWhileTheBoardIsNotHeardToRun() {
        let stops: [(name: String, stop: (BoardRig) -> Void)] = [
            ("silent", { $0.pass(60, silent: true) }),
            ("stale", { $0.power(.stale); $0.pass(60) }),
            ("off", { $0.power(.off); $0.pass(60) }),
            ("starting", { $0.power(.starting); $0.pass(60) }),
            ("in flight", { $0.power(.inFlight); $0.pass(60) }),
            ("a download", { $0.device.isDownloading = true; $0.pass(60) }),
        ]
        for (name, stop) in stops {
            rig = BoardRig()
            rig.rocket { $0.pidKp = 0.2; $0.cameraType = 1; $0.imuRateHz = 960 }
            connect()
            report()
            XCTAssertEqual(rig.sent, [.pid, .camera, .imuRate], name)
            XCTAssertEqual(rig.device.settingsLink.acknowledged, 3, name)
            rig.pass(1.25)
            stop(rig)
            XCTAssertEqual(rig.owed, [.camera, .imuRate], name)
            XCTAssertEqual(rig.syncer.sentGroups, [.pid], name)
            rig.disconnect()

            connect()
            report()
            XCTAssertEqual(rig.sent, [.camera, .imuRate], name)
            XCTAssertEqual(rig.settings.pidKp, 0.12, "\(name): the board was changed since")
        }
    }

    // MARK: - What a connection leaves open

    /// The board may still hand on what the last connection wrote, so the next
    /// one's writes count only after that. Also when the app was working on
    /// another board as the link dropped.
    func testWhatWasLeftOpenGoesOnAfterAnotherBoardWasAttached() {
        rig.rocket { $0.pidKp = 0.2; $0.imuRateHz = 960 }
        connect()
        report()
        XCTAssertEqual(rig.sent, [.pid, .imuRate])
        let other = BLEDevice(peripheral: nil, name: "TR-R-Other")
        other.isConnected = true
        rig.syncer.attach(device: other, store: rig.store)
        settleMainQueue()
        rig.device.onDisconnect()

        connect()
        report()
        XCTAssertEqual(rig.sent, [.pid, .imuRate], "sent again")
        rig.pass(2.5)
        XCTAssertEqual(rig.owed, [.pid, .imuRate], "the last connection's two first")
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [.imuRate])
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [])
    }

    /// A link that drops again and again sends the same settings each time. The
    /// out computer's queue has 20 places and keeps one of each command, and one
    /// more may be on its way: no more than those 21 are waited for.
    func testManyDroppedLinksLeaveNoMoreOpenThanTheBoardCanHave() {
        rig.rocket { $0.pidKp = 0.2; $0.cameraType = 1; $0.imuRateHz = 960 }
        for (drops, open) in [(1, 3), (7, 21), (20, 21)] {
            rig.openApp()
            for _ in 0..<drops {
                connect()
                report()
                XCTAssertEqual(rig.sent.count, 3)
                rig.disconnect()
            }
            connect()
            XCTAssertEqual(rig.device.settingsLink.writes, open, "after \(drops)")
        }
        report()
        rig.pass(23 * 1.25)
        XCTAssertEqual(rig.owed.count, 1)
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(state, .synced)
    }

    /// Moved to another rocket in between: the value sent and not taken is what
    /// the board may still get, so that is read, not the older one it reports.
    func testAValueLeftOpenStandsForTheReadbackOfTheNextConnection() {
        rig.rocket("Atlas") { $0.pidKp = 0.2 }
        connect()
        report()
        rig.disconnect()
        rig.rocket("Borealis")

        connect()
        report()
        XCTAssertEqual(rig.settings.pidKp, 0.2)
        XCTAssertEqual(rig.owed, [.pid], "and it is owed until it is known to be there")
        rig.pass(2.5)
        XCTAssertEqual(rig.owed, [])
        XCTAssertEqual(rig.sent, [.pid])
    }

    /// Nobody knows which board that connection was with, so what was open
    /// before it still is.
    func testAConnectionThatNeverSaidWhichBoardItIsLeavesWhatWasOpen() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        report()
        rig.disconnect()
        rig.connect()
        rig.power(.on)
        rig.device.sendMagCalRead()
        rig.disconnect()

        connect()
        report()
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [.pid], "the first connection's write comes first")
        rig.pass(1.25)
        XCTAssertEqual(rig.owed, [])
    }

    /// Everything taken: the next connection starts from nothing, and what the
    /// board reports then is what it has.
    func testAConnectionThatLeavesNothingOpen() {
        rig.rocket { $0.pidKp = 0.2 }
        connect()
        report()
        rig.pass(1.25)
        rig.disconnect()
        connect()
        report()
        XCTAssertEqual(rig.device.settingsLink.writes, 0)
        XCTAssertEqual(rig.settings.pidKp, 0.12, "changed on the board since")
    }

    // MARK: - The end of a firmware update

    private let oc = "bbbb2222-v10+20261211-1000"
    private let fc = "bbbb2222-v10+20261211-1001"

    /// The rocket was off when the update began, so at its end the run lifts
    /// the hold and turns it off again. What was held back is written right
    /// behind that: the out computer acknowledges it, and the flight computer
    /// never gets it.
    func testWhatIsSentAsAnUpdateTurnsThePowerOffIsStillOwed() {
        rig.rocket(own: [.pyro]) { $0.pidKp = 0.2; $0.cameraType = 1 }
        let before = rig.settings
        let updates = RocketUpdateStore(directory: nil)
        // As the dashboard wires them.
        rig.syncer.settingsHold = {
            updates.holdsSettings(unitID: $0.unitID, runningOC: $0.firmwareVersion, runningFC: $0.fcFirmwareVersion)
        }
        let running = updates.$running.sink { [syncer = rig.syncer!] _ in syncer.refresh() }
        defer { running.cancel() }
        connectUpdated(.off)
        XCTAssertEqual(state, .waitingForPower([.pid, .camera, .pyro]))

        // Both images are on the rocket: the run has only to see them running.
        let device = rig.device!
        let run = RocketUpdateSession(ota: OTASession(linkLookup: { device }), store: updates, linkLookup: { device })
        run.onFinished = { [syncer = rig.syncer!] _ in syncer.refresh() }
        run.start(oc: Data(), fc: Data(), target: RocketUpdateTarget(ocVersion: oc, fcVersion: fc), mode: .finish)
        waitUntil("the run turns the power on") { self.rig.payloads(of: 8).count == 1 }
        settleMainQueue()
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.heldText))
        rig.power(.on)
        rig.report("config_pyro")
        waitUntil("the run ends") { !run.isRunning }
        XCTAssertEqual(run.phase, .done(RocketUpdateTarget(ocVersion: oc, fcVersion: fc)))
        settleMainQueue()
        XCTAssertEqual(rig.payloads(of: 8).map { $0.last }, [1, 0], "on, and off again")
        XCTAssertEqual(rig.commands.map(\.command), [8, 8, 13, 33, 34], "held until then")
        XCTAssertEqual(device.settingsLink.acknowledged, 3)

        rig.power(.off)
        rig.pass(60)
        XCTAssertEqual(rig.owed, [.pid, .camera, .pyro])
        XCTAssertEqual(state, .waitingForPower([.pid, .camera, .pyro]))
        rig.disconnect()

        connectUpdated(.on)
        XCTAssertEqual(rig.sent, [.pid, .camera, .pyro], "all of it again")
        XCTAssertEqual(rig.syncer.readGroups.filter { [.pid, .camera, .pyro].contains($0) }, [])
        for g in [ConfigGroup.pid, .camera, .pyro] { XCTAssertTrue(g.same(rig.settings, before!), "\(g)") }
    }

    /// A connection to the board, on the versions of the update. It reports the
    /// settings it had before: with the power off, its out computer does.
    private func connectUpdated(_ power: BoardPower) {
        rig.connect()
        rig.device.readsCalibration = false
        rig.device.settingsLink.calibrationsSynced = true
        rig.power(power)
        rig.report("config_identity", ["uid": rig.unitID, "fw": oc])
        rig.feed(#"{"type":"fc_identity","fc_fw":""# + fc + #"","fc_board":"V10"}"#)
        rig.report("config")
        rig.report("config_pyro", power == .on ? [:] : ["src": "oc", "fnv": nil, "camsrc": "oc"])
    }

    /// The update looks at the rocket every 50 ms of real time.
    private func waitUntil(_ what: String, _ predicate: () -> Bool) {
        let deadline = Date().addingTimeInterval(10)
        while !predicate() {
            guard Date() < deadline else { return XCTFail("timed out waiting for: \(what)") }
            RunLoop.main.run(mode: .default, before: Date().addingTimeInterval(0.002))
        }
    }
}
