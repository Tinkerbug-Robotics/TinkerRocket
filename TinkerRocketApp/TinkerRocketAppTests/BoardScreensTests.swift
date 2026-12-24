//
//  BoardScreensTests.swift
//  TinkerRocketAppTests
//
//  What the screens of a connected board show of its rocket: the pre-flight
//  page, the dashboard's line to it, its rocket card and its settings go by the
//  board on screen, whichever one is being synced, and the pyro fields wait for
//  the limits of a channel that fires on the way up. What they show of a board
//  in no rocket. And what the app asks about a board that connects. Hosted, and
//  async for the teardown (iOS 26.2, see SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class BoardScreensTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var store: RocketProfileStore!
    private var preflight: PreflightStore!
    private var syncer: ActiveRocketSyncer!
    /// The clock the boards' telemetry arrives by.
    private var now = Date(timeIntervalSinceReferenceDate: 800_000_000)

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("BoardScreensTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "BoardScreensTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        store = RocketProfileStore(directory: directory.appendingPathComponent("rockets"), defaults: defaults)
        // Every rocket's checklist is the settings step.
        preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        preflight.addMasterItem(.auto(.settingsSynced))
        syncer = ActiveRocketSyncer()
    }

    override func tearDown() async throws {
        syncer.detach()
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - Pre-flight

    /// Two flight computers are connected directly, and only one of them is
    /// synced. The other's checklist is its own rocket's, and its settings step
    /// waits, though the synced one's is done.
    func testAPreflightIsOfTheBoardOnScreen() async throws {
        let synced = board(), other = board()
        rocket("Atlas", board: "BOARD1")
        rocket("Borealis", board: "BOARD2")
        syncer.attach(device: synced, store: store)
        report(synced)
        report(other, uid: "BOARD2")
        await settle()
        XCTAssertEqual(syncer.syncState, .synced)
        XCTAssertEqual(store.activeProfile?.name, "Atlas")

        var shown = labels(await host(PreflightRunView(device: synced)))
        XCTAssertTrue(shown.contains("Atlas"), "\(shown)")
        XCTAssertTrue(shown.contains("All 1 steps complete"), "\(shown)")
        shown = labels(await host(PreflightRunView(device: other)))
        XCTAssertTrue(shown.contains("Borealis"), "\(shown)")
        XCTAssertFalse(shown.contains("Atlas"), "\(shown)")
        XCTAssertTrue(shown.contains("0 of 1 steps done"), "\(shown)")
        XCTAssertTrue(shown.contains(ActiveRocketSyncer.readingText), "\(shown)")

        shown = labels(await host(PreflightAdvisoryRow(device: synced) {}))
        XCTAssertTrue(shown.contains { $0.contains("Preflight complete") }, "\(shown)")
        shown = labels(await host(PreflightAdvisoryRow(device: other) {}))
        XCTAssertTrue(shown.contains { $0.contains("Preflight 0/1") }, "\(shown)")
    }

    func testABoardInNoRocketHasNoChecklist() async throws {
        store.setActive(rocket("Atlas"))
        let board = board()
        var shown = labels(await host(PreflightRunView(device: board)))
        XCTAssertTrue(shown.contains(ActiveRocketSyncer.readingText), "it has not said which board it is: \(shown)")

        report(board)
        for view in [AnyView(PreflightRunView(device: board)), AnyView(PreflightAdvisoryRow(device: board) {})] {
            shown = labels(await host(view))
            XCTAssertFalse(shown.contains { $0.contains("Atlas") || $0.contains("0/1") }, "\(shown)")
        }
        XCTAssertEqual(shown, [], "no line on the dashboard")
        shown = labels(await host(PreflightRunView(device: board)))
        XCTAssertTrue(shown.contains("Not in a rocket"), "\(shown)")
        XCTAssertTrue(shown.contains("Choose the rocket this board flies in to run its checklist."), "\(shown)")
    }

    func testABaseStationsPreflightIsTheActiveRockets() async throws {
        let station = BLEDevice(peripheral: nil, name: "TR-B-Test")
        station.isConnected = true
        var shown = labels(await host(PreflightRunView(device: station)))
        XCTAssertTrue(shown.contains("No active rocket"), "\(shown)")

        store.setActive(rocket("Atlas"))
        shown = labels(await host(PreflightRunView(device: station)))
        XCTAssertTrue(shown.contains("Atlas"), "\(shown)")
        XCTAssertTrue(shown.contains("Needs a direct connection"), "\(shown)")
    }

    // MARK: - The dashboard's rocket card

    /// It says the rocket of its own board, whichever one is being synced, and
    /// checks that rocket's guidance.
    func testARocketCardIsOfTheBoardOnScreen() async throws {
        let synced = board(), other = board()
        rocket("Atlas", board: "BOARD1")
        store.edit(rocket("Borealis", board: "BOARD2")) { $0.guidanceEnabled = true }
        syncer.attach(device: synced, store: store)
        for (device, uid) in [(synced, "BOARD1"), (other, "BOARD2")] {
            report(device, uid: uid)
            device.receive(report: "config_guid")
        }
        await settle()
        XCTAssertEqual(store.activeRocket?.name, "Atlas")

        let guidanceOff = try XCTUnwrap(GuidanceStateCheck.rocketOff.message)
        var shown = labels(await host(NavigationStack { ActiveRocketHeader(device: synced) })).joined(separator: "\n")
        XCTAssertTrue(shown.contains("Atlas"), shown)
        XCTAssertFalse(shown.contains(guidanceOff), shown)
        shown = labels(await host(NavigationStack { ActiveRocketHeader(device: other) })).joined(separator: "\n")
        XCTAssertTrue(shown.contains("Borealis"), shown)
        XCTAssertFalse(shown.contains("Atlas"), shown)
        XCTAssertTrue(shown.contains(guidanceOff), shown)
    }

    /// One that is in no rocket, and one that has yet to say which it is. The
    /// active rocket is neither's.
    func testTheRocketCardOfABoardInNoRocket() async throws {
        store.setActive(rocket("Atlas"))
        let board = board()
        let root = await host(NavigationStack { ActiveRocketHeader(device: board) })
        XCTAssertEqual(root.labels, ["Identifying board…, Reading this board's settings..."])
        report(board)
        await settle()
        XCTAssertEqual(root.labels, ["Current Rocket, Unassigned, Choose the rocket this board flies in., Board A · "
                                     + "Flight computer"])
    }

    /// Before a board is read into its rocket, the rest is a default nobody
    /// set, and nothing to compare the board with.
    func testTheRocketCardSaysOnlyWhatTheRocketHas() async throws {
        let board = board()
        board.fcBoardRev = "V10"
        rocket("Atlas", board: "BOARD1")
        report(board)
        board.receive(report: "config_guid", ["gen": true])
        let root = await host(NavigationStack { ActiveRocketHeader(device: board) })
        XCTAssertEqual(root.labels, ["Current Rocket, Atlas, Board A · Mantis, Uncalibrated, Reading this board's "
                                     + "settings..."])

        syncer.attach(device: board, store: store)
        await settle()
        let shown = root.labels.joined(separator: "\n")
        XCTAssertTrue(shown.contains("Guidance • RunCam • Pyro off • Uncalibrated"), shown)
        XCTAssertFalse(shown.contains("Guidance is"), shown)
    }

    // MARK: - A connected board's settings

    /// The rocket's other boards are to have a change, too: those that have the
    /// setting, and not one that the rocket would refuse.
    func testAChangeNamesTheOtherBoardsItGoesTo() async throws {
        let fleet = fleet(knowing: [])
        let atlas = rocket("Atlas", board: "BOARD1")
        for (unit, name, revision) in [("BOARD2", "Twin", "V10"), ("BOARD3", "Spare", "M2")] {
            fleet.knownDevices.deviceDidReportIdentity(unitID: unit, name: name, deviceType: .rocket, networkID: 5,
                                                       rocketID: 2, pusher: nil)
            fleet.knownDevices.deviceDidReportFlightComputer(unitID: unit, fcFirmware: "test", fcBoard: revision,
                                                             ocBoard: nil)
            store.moveBoard(unit, to: atlas)
        }
        let board = connect("TR-R-Test", to: fleet)
        board.fcBoardRev = "V10"
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        XCTAssertTrue(root.labels.contains("Current Rocket"), "\(root.labels)")
        func saved() -> Set<String> { root.labels.filter { $0.hasPrefix("Saved to") } }

        try await root.openTab("Control")
        XCTAssertEqual(saved(), [])
        try await root.type("30", over: "333")
        XCTAssertEqual(store.settings(of: atlas)?.servoHz, 30)
        XCTAssertEqual(saved(), [], "refused")
        try await root.turn("Velocity Gain Scheduling", on: false)
        XCTAssertEqual(saved(), ["Saved to Atlas. Also sent to Twin when it next connects."])
        try await root.openTab("Pyro")
        try await root.turn("Enabled", on: true)
        XCTAssertEqual(saved(), ["Saved to Atlas. Also sent to Twin and Spare when they next connect."])

        store.unassignBoard("BOARD3")
        store.unassignBoard("BOARD2")
        await settle()
        XCTAssertEqual(saved(), [], "no other board")
        store.moveBoard("BOARD2", to: atlas)
        store.moveBoard("BOARD1", to: rocket("Borealis"))
        store.moveBoard("BOARD3", to: store.rocketOfBoard("BOARD1")!)
        await settle()
        XCTAssertEqual(saved(), [], "nothing was changed in this rocket")
    }

    /// What is being typed stays while the rest of the rocket's settings change.
    /// Put in another rocket, the board has that one's, and neither gets it.
    func testWhatIsHalfTypedIsForTheRocketItWasTypedFor() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas", board: "BOARD1"), borealis = rocket("Borealis")
        store.edit(borealis) { $0.servoHz = 50 }
        let board = connect("TR-R-Test", to: fleet)
        board.fcBoardRev = "V10"
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        try await root.openTab("Control")
        try await root.type("100", over: "333", leave: false)
        store.edit(atlas) { $0.pidKp = 0.2 }
        await settle()
        XCTAssertTrue(root.fields.contains("100"), "\(root.fields)")

        store.moveBoard("BOARD1", to: borealis)
        await settle()
        XCTAssertTrue(root.fields.contains("50"), "\(root.fields)")
        XCTAssertFalse(root.fields.contains("100"), "\(root.fields)")
        XCTAssertEqual(store.settings(of: atlas)?.servoHz, 333)
        XCTAssertEqual(store.settings(of: borealis)?.servoHz, 50)
    }

    /// Which rocket it is in, and below that what is the board's own.
    func testTheSettingsOfABoardInNoRocket() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas")
        let board = connect("TR-R-Test", to: fleet)
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        let own = ["Calibration", "Radio", "Network", "Firmware"]
        for power in [BoardPower.on, .off] {
            board.receive(power.rawValue)
            await settle()
            XCTAssertTrue(root.labels.isSuperset(of: ["Which rocket is Board A in?", BoardText.noRocket] + own),
                          "\(root.labels)")
            XCTAssertEqual(root.labels.contains("Power on the board to run calibrations."), power == .off,
                           "\(root.labels)")
            XCTAssertFalse(root.labels.contains("Recovery"), "\(root.labels)")
            XCTAssertEqual(root.tabs, [])
        }

        board.receive(BoardPower.on.rawValue)
        try await root.pick("Atlas")
        try await root.tap("Fly Here")
        await settle(1)
        XCTAssertTrue(root.labels.isSuperset(of: ["Current Rocket", "Recovery", "Calibration"]), "\(root.labels)")
        XCTAssertFalse(root.tabs.isEmpty)
    }

    /// Its own settings show with and without an active rocket, whose settings
    /// are changed on the rocket's page.
    func testABaseStationsSettingsNeedNoActiveRocket() async throws {
        let station = BLEDevice(peripheral: nil, name: "TR-B-Test")
        station.isConnected = true
        store.setActive(nil)
        let root = await host(SettingsView(device: station))
        let own = ["Settings are saved per rocket. Change them on the rocket's page.", "Network", "Firmware"]
        XCTAssertTrue(root.labels.isSuperset(of: ["None selected"] + own), "\(root.labels)")
        XCTAssertFalse(root.labels.contains("Summary"), "\(root.labels)")
        store.setActive(rocket("Atlas"))
        await settle()
        XCTAssertTrue(root.labels.isSuperset(of: ["Atlas", "Summary"] + own), "\(root.labels)")
        XCTAssertFalse(root.labels.contains("None selected"), "\(root.labels)")
    }

    // MARK: - The sync section

    /// The state's line says that Send All sends the settings again. The board
    /// reports every one of them, and Send All is there all the same.
    func testSendAllIsThereAfterAWriteThatFailed() async throws {
        let board = board()
        board.tapAnswersWrites = false
        var written: [UInt8] = []
        board.commandTap = { command, _ in written.append(command) }
        let atlas = rocket("Atlas", board: "BOARD1")
        syncer.attach(device: board, store: store)
        report(board)
        for type in ["imu_orient", "config_servo", "config_guid", "config_tilt", "config_roll"] {
            board.receive(report: type)
        }
        await settle()
        XCTAssertEqual(syncer.unreportedGroups, [])
        let sendAll = "Send All Settings to Board"
        let shown = labels(await host(Form { RocketSyncSection(device: board) }))
        XCTAssertFalse(shown.contains(sendAll), "\(shown)")

        store.edit(atlas) { $0.pidKp = 0.2 }
        await settle()
        while let command = written.first {
            written.removeFirst()
            board.commandWriteAnswered(failed: command == 13)
        }
        await settle()
        XCTAssertEqual(syncer.syncState, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        try press(sendAll, in: await host(Form { RocketSyncSection(device: board) }))
        await settle()
        XCTAssertTrue(written.contains(13), "written again")
    }

    // MARK: - A board that connects

    /// A base station is on the dashboard, and stays the active device, when a
    /// flight computer that was never set up connects. It is asked about.
    func testANewFlightComputerBesideABaseStationIsSetUp() async throws {
        let fleet = fleet(knowing: ["BASE1"])
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        connectBaseStation(to: fleet)
        await settle()
        XCTAssertEqual(asked(on: root), [])

        report(connect("TR-R-Test", to: fleet))
        await waitForSheet("Hardware ID: BOARD1", on: root)
        XCTAssertEqual(fleet.activeDevice?.unitID, "BASE1")
    }

    /// Two that were never set up are asked about one after the other, each
    /// once per connection. The sheet closes with its board's link.
    func testABoardIsAskedAboutOncePerConnection() async throws {
        let fleet = fleet(knowing: [])
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        connectBaseStation(to: fleet)
        await waitForSheet("Hardware ID: BASE1", on: root)
        let board = connect("TR-R-Test", to: fleet)
        report(board)
        await settle()
        XCTAssertTrue(asked(on: root).contains("Hardware ID: BASE1"), "\(asked(on: root))")
        try press("Skip", in: try XCTUnwrap(root.presentedViewController))
        await waitForSheet("Hardware ID: BOARD1", on: root)
        drop(board, from: fleet)
        await waitForSheet(nil, on: root)

        let next = connect("TR-R-Test", to: fleet)
        report(next)
        await waitForSheet("Hardware ID: BOARD1", on: root)
        await close(root)
        report(next)
        await settle(1)
        XCTAssertEqual(asked(on: root), [], "closed, it stays away")
    }

    /// Links that are gone before the sheet is up, or while it comes and goes:
    /// the next connection is asked about all the same.
    func testABoardIsAskedAboutThoughItsLastLinkWasGoneAtOnce() async throws {
        for (known, question) in [([], "Hardware ID: BOARD1"), (["BOARD1"], "Which rocket is Board A in?")] {
            let fleet = fleet(knowing: known)
            let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
            for seconds in [0, 0, 0.02, 0.2, 0.5] {
                let board = connect("TR-R-Test", to: fleet)
                report(board)
                await settle(seconds)
                for _ in 0..<1000 where known.isEmpty && board.asked.isEmpty { await Task.yield() }
                drop(board, from: fleet)
            }
            report(connect("TR-R-Test", to: fleet))
            await waitForSheet(question, on: root)
        }
    }

    /// Setting it up put it in a rocket. The sync has yet to see that, and the
    /// app must not ask for a moment which rocket it is in.
    func testABoardThatWasJustSetUpIsNotAskedForItsRocket() async throws {
        let fleet = fleet(knowing: [])
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        report(connect("TR-R-Test", to: fleet))
        await waitForSheet("Hardware ID: BOARD1", on: root)
        try press("Skip", in: try XCTUnwrap(root.presentedViewController))
        XCTAssertNotNil(store.rocketOfBoard("BOARD1"))
        for _ in 0..<100 {
            XCTAssertFalse(asked(on: root).contains("Which rocket is Board A in?"))
            await settle(0.01)
        }
        await waitForSheet(nil, on: root)
    }

    /// One that is set up and in no rocket: which one is it in? That waits for
    /// a setup sheet that is up. Closed, it stays away for this connection,
    /// too. A board that was put in a rocket and lost it is asked about again.
    func testWhichRocketABoardIsInIsAskedOncePerConnection() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas")
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        connectBaseStation(to: fleet)
        await waitForSheet("Hardware ID: BASE1", on: root)
        let board = connect("TR-R-Test", to: fleet)
        report(board)
        await settle()
        XCTAssertTrue(asked(on: root).contains("Hardware ID: BASE1"), "\(asked(on: root))")
        try press("Skip", in: try XCTUnwrap(root.presentedViewController))
        await waitForSheet("Which rocket is Board A in?", on: root)
        await close(root)
        report(board)
        await settle(1)
        XCTAssertEqual(asked(on: root), [], "closed, it stays away")

        drop(board, from: fleet)
        report(connect("TR-R-Test", to: fleet))
        await waitForSheet("Which rocket is Board A in?", on: root)
        store.moveBoard("BOARD1", to: atlas)
        await waitForSheet(nil, on: root)
        store.deleteRocket(atlas)
        await waitForSheet("Which rocket is Board A in?", on: root)
    }

    /// What the board is, and under the rocket chosen what the move does: that
    /// goes by the board's power, also while the sheet is up.
    func testTheSetupSheetSaysWhatTheChoiceDoes() async throws {
        let fleet = fleet(knowing: [])
        let atlas = rocket("Atlas")
        store.edit(atlas) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 2 }
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD2", name: "Twin", deviceType: .rocket, networkID: 5,
                                                   rocketID: 1, pusher: nil)
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        let board = connect("TR-R-Test", to: fleet)
        board.fcBoardRev = "M2"
        report(board)
        await waitForSheet("Hardware ID: BOARD1", on: root)
        let sheet = try XCTUnwrap(root.presentedViewController)
        XCTAssertTrue(sheet.labels.isSuperset(of: [
            "New Beetle", "Board ID", "The rocket this board flies in.",
            "1–254, unique within your network. With transmit slots on, each board gets its own slot.",
        ]), "\(sheet.labels)")
        try await sheet.tap("Save & Connect", disabled: true)

        let choices = try await sheet.menuItems()
        XCTAssertEqual(choices.titles, ["Choose…", "Atlas", "New rocket"], "not Unassigned")
        try await sheet.pick("Atlas")
        let sent = "Pyro. Pyro: CH1 2.0s after apogee, CH2 off, CH3 off, CH4 off. Anything not set on Atlas is read"
            + " from the board."
        XCTAssertTrue(sheet.labels.contains("The rocket this board flies in. Atlas's settings are sent to the board"
                                            + " now: \(sent)"), "\(sheet.labels)")
        board.receive(BoardPower.off.rawValue)
        await settle()
        XCTAssertTrue(sheet.labels.contains("The rocket this board flies in. Atlas's settings are sent to the board"
                                            + " the next time it is connected and powered on: \(sent)"), "\(sheet.labels)")
        XCTAssertNil(store.rocketOfBoard("BOARD1"))
        try await sheet.tap("Save & Connect")
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), atlas)
        await waitForSheet(nil, on: root)
    }

    /// Of a board that is in no rocket: why, when the app knows, and what the
    /// choice does, before the button that does it. Not Now is for as long as it
    /// stays connected and in none.
    func testWhichRocketSaysWhyItAsks() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas")
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        var board = connect("TR-R-Test", to: fleet)
        report(board)
        let question = "Which rocket is Board A in?"
        await waitForSheet(question, on: root)
        var sheet = try XCTUnwrap(root.presentedViewController)
        XCTAssertTrue(sheet.labels.contains("No settings are read from or sent to this board until it is in a rocket."
                                            + " It keeps the ones it has now, pyro channels included."), "\(sheet.labels)")
        try await sheet.tap("Fly Here", disabled: true)
        let choices = try await sheet.menuItems()
        XCTAssertEqual(choices.titles, ["Choose…", "Atlas", "New rocket"], "not Unassigned")
        try await sheet.pick("Atlas")
        XCTAssertTrue(sheet.labels.contains("The rocket this board flies in. The board's settings, pyro channels"
                                            + " included, are read into Atlas now."), "\(sheet.labels)")
        try await sheet.tap("Fly Here")
        XCTAssertEqual(store.rocketOfBoard("BOARD1"), atlas)
        await waitForSheet(nil, on: root)

        for (reason, why) in [(nil, BoardText.lastIn(rocket: "Atlas")), (.erased, BoardText.erased(rocket: "Atlas"))]
            as [(UnassignReason?, String)] {
            drop(board, from: fleet)
            store.moveBoard("BOARD1", to: atlas)
            store.unassignBoard("BOARD1", reason: reason)
            board = connect("TR-R-Test", to: fleet)
            report(board)
            await waitForSheet(question, on: root)
            sheet = try XCTUnwrap(root.presentedViewController)
            XCTAssertTrue(sheet.labels.contains(why), "\(sheet.labels)")
            try await sheet.tap("Not Now")
            await waitForSheet(nil, on: root)
            report(board)
            await settle(1)
            XCTAssertEqual(asked(on: root), [], "put off, it stays away")
        }
    }

    /// Not Now, and then the board is put in a rocket on another screen. When it
    /// loses that one it is asked about again, on the same connection.
    func testABoardThatWasPutOffIsAskedAboutWhenItLosesARocket() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas")
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        report(connect("TR-R-Test", to: fleet))
        let question = "Which rocket is Board A in?"
        await waitForSheet(question, on: root)
        try await XCTUnwrap(root.presentedViewController).tap("Not Now")
        await waitForSheet(nil, on: root)
        store.moveBoard("BOARD1", to: atlas)
        await settle(1)
        XCTAssertEqual(asked(on: root), [], "it is in one")
        store.deleteRocket(atlas)
        await waitForSheet(question, on: root)
    }

    /// The sheet stays up when the board it asks about goes and another is in no
    /// rocket. What was picked is not for that one.
    func testTheRocketPickedForOneBoardIsNotForTheNext() async throws {
        let fleet = fleet(knowing: ["BOARD1", "BOARD2"])
        rocket("Atlas")
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        let first = connect("TR-R-Test", to: fleet), second = connect("TR-R-Test", to: fleet)
        report(first)
        report(second, uid: "BOARD2")
        second.receive(report: "config_identity", ["uid": "BOARD2", "un": "Board B"])
        await waitForSheet("Which rocket is Board A in?", on: root)
        try await XCTUnwrap(root.presentedViewController).pick("Atlas")
        drop(first, from: fleet)
        await waitForSheet("Which rocket is Board B in?", on: root)
        try await XCTUnwrap(root.presentedViewController).tap("Fly Here", disabled: true)
        XCTAssertNil(store.rocketOfBoard("BOARD2"))
    }

    /// Of two flight computers, the one whose rocket is to be picked is synced.
    func testOpeningTheRocketPickerOfABoardAttachesIt() async throws {
        let fleet = fleet(knowing: ["BOARD1", "BOARD2"])
        let first = connect("TR-R-Test", to: fleet), second = connect("TR-R-Test", to: fleet)
        report(first)
        report(second, uid: "BOARD2")
        await settle()
        XCTAssertTrue(syncer.isAttached(first))
        _ = await host(NavigationStack { RocketProfileView(device: second) }.environmentObject(fleet))
        XCTAssertTrue(syncer.isAttached(second))
        XCTAssertTrue(fleet.toolbarDevice === second, "and the toolbar's screens are its own")
    }

    // MARK: - Pyro

    /// A board whose first channel lights a stage, and that has not reported
    /// that channel's limits. The rocket has a max tilt since launch of its own.
    private func stagingBoard() async -> BLEDevice {
        let board = board()
        let atlas = rocket("Atlas", board: "BOARD1")
        store.edit(atlas) { $0.pyro1MaxTiltEverDeg = 70 }
        store.delivered([.pyro], to: "BOARD1")
        syncer.attach(device: board, store: store)
        report(board, pyro: ["p1e": true, "p1m": 2, "p1v": 1.5, "p1t": 25])
        await settle()
        XCTAssertTrue(syncer.isMatched(board))
        XCTAssertFalse(syncer.isPyroMatched(board))
        return board
    }

    /// What the first fields on the screen hold: the delay, then the max tilt
    /// since launch and when it fires.
    private func delayAndTilts(_ root: UIViewController) -> [String] {
        views(UITextField.self, in: root.view)
            .sorted { $0.convert($0.bounds, to: nil).minY < $1.convert($1.bounds, to: nil).minY }
            .prefix(3).map { $0.text ?? "" }
    }

    func testThePyroSheetWaitsForTheLimits() async throws {
        let board = await stagingBoard()
        let root = await host(PyroConfigSheet(device: board, channel: 1))
        XCTAssertTrue(labels(root).contains(ActiveRocketSyncer.readingText), "\(labels(root))")
        XCTAssertEqual(delayAndTilts(root), [])

        board.receive(report: "config_pyro_lim", ["p1te": 50])
        await settle()
        XCTAssertEqual(delayAndTilts(root), ["1.50", "50", "25"])
    }

    /// Firmware from before they were reported: the rocket keeps its own.
    func testThePyroSheetOpensOnceTheWaitForTheLimitsIsOver() async throws {
        let board = await stagingBoard()
        let root = await host(PyroConfigSheet(device: board, channel: 1))
        for _ in 0..<3 {
            XCTAssertEqual(delayAndTilts(root), [])
            now += 1.25
            board.receive(BoardPower.on.rawValue)
            await settle()
        }
        XCTAssertEqual(delayAndTilts(root), ["1.50", "70", "25"])
    }

    func testThePyroTabOfTheSettingsWaitsForTheLimits() async throws {
        let board = await stagingBoard()
        let root = await host(SettingsView(device: board))
        try await root.openTab("Pyro")
        XCTAssertTrue(labels(root).contains(ActiveRocketSyncer.readingText), "\(labels(root))")
        XCTAssertFalse(labels(root).contains("Pyro Channel 1"), "\(labels(root))")

        board.receive(report: "config_pyro_lim", ["p1te": 50])
        await settle()
        XCTAssertTrue(labels(root).contains("Pyro Channel 1"), "\(labels(root))")
        XCTAssertEqual(delayAndTilts(root), ["1.50", "50", "25"])
    }

    /// Of two flight computers, the one whose channel is opened is synced: the
    /// sheet waits for that.
    func testOpeningThePyroSheetOfABoardAttachesIt() async throws {
        let fleet = fleet(knowing: ["BOARD1", "BOARD2"])
        rocket("Atlas", board: "BOARD1")
        rocket("Borealis", board: "BOARD2")
        let first = connect("TR-R-Test", to: fleet), second = connect("TR-R-Test", to: fleet)
        report(first)
        report(second, uid: "BOARD2", pyro: ["p1v": 2.5])
        await settle()
        XCTAssertTrue(syncer.isAttached(first))
        let root = await host(PyroConfigSheet(device: second, channel: 1))
        await settle()
        XCTAssertTrue(syncer.isAttached(second))
        XCTAssertEqual(delayAndTilts(root), ["2.5"], "\(root.labels)")
    }

    /// A flight computer that has none stored reports none. Save states all four
    /// channels as they are shown, and they are the rocket's from then on.
    func testSavingThePyroSheetSetsAllFourChannels() async throws {
        let board = board()
        let atlas = rocket("Atlas", board: "BOARD1")
        syncer.attach(device: board, store: store)
        report(board, pyro: ["fnv": false])
        await settle()
        XCTAssertFalse(store.owned(by: atlas).contains(.pyro))
        let root = await host(PyroConfigSheet(device: board, channel: 1))
        try await root.tap("Save")
        XCTAssertTrue(store.owned(by: atlas).contains(.pyro))
    }

    // MARK: - The fin test

    /// Its sliders run over the fin travel of the board's own rocket, whichever
    /// one is active, and wait until the board is known to have it.
    func testTheFinTestIsOverTheFinTravelOfTheBoardsRocket() async throws {
        let synced = board(), other = board()
        store.edit(rocket("Atlas", board: "BOARD1")) { $0.finTravelDeg = 30 }
        store.edit(rocket("Borealis", board: "BOARD2")) { $0.finTravelDeg = 80 }
        store.setActive(store.rocketOfBoard("BOARD2"))
        syncer.attach(device: synced, store: store)
        let root = await host(ServoTestSheet(device: synced))
        XCTAssertTrue(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
        var travel = await finTravel(root)
        XCTAssertEqual(travel, [])

        report(synced)
        await settle()
        XCTAssertFalse(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
        travel = await finTravel(root)
        XCTAssertEqual(travel, ["-15.0°", "15.0°"])

        report(other, uid: "BOARD2")
        let waiting = await host(ServoTestSheet(device: other))
        XCTAssertTrue(waiting.labels.contains(ActiveRocketSyncer.readingText), "\(waiting.labels)")
        travel = await finTravel(waiting)
        XCTAssertEqual(travel, [])
    }

    /// Through a base station, over that of the rocket it moves, once its board
    /// is known to have it.
    func testTheRelayedFinTestIsOfTheFocusedRocket() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        store.edit(rocket("Atlas", board: "BOARD1")) { $0.finTravelDeg = 30 }
        store.setActive(rocket("Borealis"))
        let station = try baseStationHearingBoardA(fleet)
        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":16}"#)
        let root = await host(ServoTestSheet(device: station).environmentObject(fleet))
        XCTAssertTrue(root.labels.contains(ServoTestView.unboundRelayReason), "\(root.labels)")
        var travel = await finTravel(root)
        XCTAssertEqual(travel, [])
        store.delivered([.servo], to: "BOARD1")
        await settle()
        XCTAssertFalse(root.labels.contains(ServoTestView.unboundRelayReason), "\(root.labels)")
        travel = await finTravel(root)
        XCTAssertEqual(travel, ["-15.0°", "15.0°"])
    }

    /// The angles at the two ends of the first servo's slider. None: it can't be
    /// moved.
    private func finTravel(_ root: UIViewController) async -> [String] {
        var angles: [String] = []
        for end in [\UISlider.minimumValue, \UISlider.maximumValue] {
            guard let slider = views(UISlider.self, in: root.view).first, slider.isEnabled else { return [] }
            slider.value = slider[keyPath: end]
            slider.sendActions(for: .valueChanged)
            await settle()
            angles += root.labels.filter { $0.hasSuffix("°") && $0 != "0.0°" }
        }
        return angles
    }

    /// Both are about its rocket's settings.
    func testABoardInNoRocketHasNoPyroSheetAndNoFinTest() async throws {
        let board = board()
        board.fcBoardRev = "V10"
        report(board)
        let root = await host(ScrollView {
            PyroChannelsView(device: board)
            TestingControlsView(device: board, activeSheet: .constant(nil))
        })
        try await root.tap("CH 1, Disabled", disabled: true)
        try await root.tap("Servo Test", disabled: true)
        await settle()
        XCTAssertNil(root.presentedViewController)

        rocket("Atlas", board: "BOARD1")
        await settle()
        try await root.tap("Servo Test")
        try await root.tap("CH 1, Disabled")
        await settle()
        XCTAssertNotNil(root.presentedViewController)
    }

    /// A rocket heard through a base station shows its settings' triggers while
    /// its board is known to have them.
    func testTheRelayedTilesAreKnownOnceTheBoardHasTheChannels() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas", board: "BOARD1")
        store.edit(atlas) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 2 }
        let station = try baseStationHearingBoardA(fleet)
        let root = await host(ScrollView {
            ConnectedDashboardView(device: station, fleet: fleet, locationManager: LocationManager(),
                                   activeSheet: .constant(nil))
        })
        func firstTile() -> String? { root.labels.first { $0.hasPrefix("CH 1") } }
        XCTAssertTrue(firstTile()?.hasSuffix("Trigger unknown") == true, "\(root.labels)")
        XCTAssertTrue(root.labels.contains(PyroChannelsView.unboundRelayPyroNote), "\(root.labels)")
        store.delivered([.pyro], to: "BOARD1")
        await settle()
        XCTAssertTrue(firstTile()?.hasSuffix("2.0s after apogee") == true, "\(root.labels)")
        XCTAssertFalse(root.labels.contains(PyroChannelsView.unboundRelayPyroNote), "\(root.labels)")
    }

    /// Which rocket a board heard through a base station is in, by this phone's
    /// list. The strip says it of the one its radio follows, which alone has no
    /// header.
    func testABoardHeardOverTheRadioIsShownWithItsRocket() async throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        // Not in a ScrollView: what is in one is listed twice.
        let root = await host(VStack {
            ConnectedFleetView(fleet: fleet, locationManager: LocationManager(), activeSheet: .constant(nil))
        })
        XCTAssertEqual(rockets(root), ["Unassigned"])
        rocket("Atlas", board: "BOARD1")
        await settle()
        XCTAssertEqual(rockets(root), ["Atlas"])

        // Of two each has a header. This phone has never had the second one.
        station.remoteRockets.append(RemoteRocket(baseStationDeviceID: UUID(), rocketID: 2, unitName: "Board B"))
        await settle()
        XCTAssertEqual(rockets(root), ["Atlas", "Atlas"])
        know("BOARD2", "Board B", id: 2, in: fleet)
        await settle()
        XCTAssertEqual(rockets(root), ["Atlas", "Atlas", "Unassigned"])
        rocket("Borealis", board: "BOARD2")
        await settle()
        XCTAssertEqual(rockets(root), ["Atlas", "Atlas", "Borealis"])
    }

    /// Of two boards with one Board ID it is the one with the name; with
    /// neither's, nobody knows which.
    func testOfTwoBoardsWithOneIDItIsTheOneWithTheName() async throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        know("BOARD2", "Board B", id: 1, in: fleet)
        rocket("Atlas", board: "BOARD1")
        rocket("Borealis", board: "BOARD2")
        for (name, expected) in [("Board B", ["Borealis"]), ("Board A", ["Atlas"]), ("Board C", [])] {
            station.remoteRockets = [RemoteRocket(baseStationDeviceID: UUID(), rocketID: 1, unitName: name)]
            let root = await host(BaseStationStripView(bs: station, knownDevices: fleet.knownDevices))
            XCTAssertEqual(rockets(root), expected, name)
        }
    }

    /// What is said of the rockets the boards are in, from the top.
    private func rockets(_ root: UIViewController) -> [String] {
        let line = "Current Rocket: "
        return labels(root).filter { $0.hasPrefix(line) }.map { String($0.dropFirst(line.count)) }
    }

    func testTheNoteOfAFlightComputerWithNoPyroConfig() async throws {
        let board = board()
        report(board, pyro: ["fnv": false])
        let shown = labels(await host(PyroChannelsView(device: board)))
        XCTAssertTrue(shown.contains("Flight computer has no deployment settings. Set a channel to store them."),
                      "\(shown)")
    }

    // MARK: - Setup

    /// A flight computer connected directly. Which one it is it says with
    /// `report`.
    private func board() -> BLEDevice {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.nowProvider = { [weak self] in self?.now ?? .distantPast }
        device.isConnected = true
        return device
    }

    /// A fleet that hands its flight computer to the syncer, on a phone that has
    /// set up the boards `known`.
    private func fleet(knowing known: [String]) -> BLEFleet {
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        fleet.onDirectRocketChange = { [syncer, store] device in
            if let device { syncer!.attach(device: device, store: store!) } else { syncer!.detach() }
        }
        known.forEach(fleet.knownDevices.markProvisioned)
        return fleet
    }

    private func connectBaseStation(to fleet: BLEFleet) {
        connect("TR-B-Test", to: fleet).receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
    }

    /// On the dashboard, with the rocket of BOARD1 in focus, a board the phone
    /// knows.
    private func baseStationHearingBoardA(_ fleet: BLEFleet) throws -> BLEDevice {
        know("BOARD1", "Board A", id: 1, in: fleet)
        connectBaseStation(to: fleet)
        let station = try XCTUnwrap(fleet.activeDevice)
        station.remoteRockets = [RemoteRocket(baseStationDeviceID: UUID(), rocketID: 1, unitName: "Board A")]
        station.focusRocketID = 1
        return station
    }

    /// The board was here before, on the base station's network.
    private func know(_ unitID: String, _ name: String, id: UInt8, in fleet: BLEFleet) {
        fleet.knownDevices.deviceDidReportIdentity(unitID: unitID, name: name, deviceType: .rocket, networkID: 5,
                                                   rocketID: id, pusher: nil)
    }

    /// What the sheet over `root` says. Empty: there is none.
    private func asked(on root: UIViewController) -> [String] {
        root.presentedViewController.map(labels) ?? []
    }

    /// Waits until the sheet over `root` is up and says `text`; nil: until there
    /// is none.
    private func waitForSheet(_ text: String?, on root: UIViewController, line: UInt = #line) async {
        for _ in 0..<200 {
            let sheet = root.presentedViewController
            if let text {
                if let sheet, !sheet.isBeingPresented, !sheet.isBeingDismissed, labels(sheet).contains(text) { return }
            } else if sheet == nil {
                return
            }
            await settle(0.05)
        }
        XCTFail("\(asked(on: root))", line: line)
    }

    /// Closes the sheet over `root` as a swipe does.
    private func close(_ root: UIViewController) async {
        guard let sheet = root.presentedViewController, let presentation = sheet.presentationController else { return }
        sheet.dismiss(animated: false)
        await settle(0.3)
        presentation.delegate?.presentationControllerDidDismiss?(presentation)
        await settle(1)
    }

    private func press(_ label: String, in root: UIViewController) throws {
        let button = try XCTUnwrap(elements(root.view!).first { $0.accessibilityLabel == label }, "\(labels(root))")
        XCTAssertTrue(button.accessibilityActivate())
    }

    /// A link that came up, through the fleet.
    @discardableResult
    private func connect(_ name: String, to fleet: BLEFleet) -> BLEDevice {
        let link = UUID()
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        device.nowProvider = { [weak self] in self?.now ?? .distantPast }
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    private func drop(_ board: BLEDevice, from fleet: BLEFleet) {
        fleet.linkDidDrop(board.peripheralID!, name: "Test") {}
    }

    @discardableResult
    private func rocket(_ name: String, board: String? = nil) -> UUID {
        let id = store.addRocket(name: name).id
        if let board { store.moveBoard(board, to: id) }
        return id
    }

    /// The board runs and reports the settings of a factory-new one, but for
    /// `pyro`.
    private func report(_ board: BLEDevice, uid: String = "BOARD1", pyro: [String: Any?] = [:]) {
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config")
        board.receive(report: "config_pyro", pyro)
        board.receive(report: "config_identity", ["uid": uid])
    }

    private func host<V: View>(_ view: V) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 1600)
        let controller = UIHostingController(rootView: view
            .environmentObject(store)
            .environmentObject(syncer)
            .environmentObject(preflight)
            .environmentObject(BLEFleet()))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle()
        return controller
    }

    private func labels(_ root: UIViewController) -> [String] {
        elements(root.view!).compactMap(\.accessibilityLabel)
    }

    private func elements(_ element: Any) -> [NSObject] {
        guard let o = element as? NSObject else { return [] }
        let children = (o.accessibilityElements ?? []) + ((o as? UIView)?.subviews ?? [])
        return (o.isAccessibilityElement ? [o] : []) + children.flatMap(elements)
    }

    /// Those shown: a list keeps the rows it took off the screen, hidden.
    private func views<T: UIView>(_ type: T.Type, in view: UIView) -> [T] {
        if view.isHidden { return [] }
        return ((view as? T).map { [$0] } ?? []) + view.subviews.flatMap { views(type, in: $0) }
    }

    private func settle(_ seconds: TimeInterval = 0.5) async {
        try? await Task.sleep(nanoseconds: UInt64(seconds * 1_000_000_000))
    }
}
