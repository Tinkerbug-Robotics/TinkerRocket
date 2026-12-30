//
//  BoardScreensTests.swift
//  TinkerRocketAppTests
//
//  What the screens of a connected board show of its rocket: the dashboard's
//  line to the pre-flight checklist, its rocket card and its settings go by the
//  board on screen, whichever one is being synced, the checklist itself by the
//  board of its rocket, and the pyro fields wait for the limits of a channel
//  that fires on the way up. What they show of a board in no rocket. And what
//  the app asks about a board that connects. Hosted, and async for the teardown
//  (iOS 26.2, see SettingsNavigationTests).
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
    /// waits, and says for which board, though the synced one's is done.
    func testAPreflightIsOfTheBoardOnScreen() async throws {
        let synced = board(), other = board()
        let fleet = fleet(of: synced, other)
        let atlas = rocket("Atlas", board: "BOARD1"), borealis = rocket("Borealis", board: "BOARD2")
        syncer.attach(device: synced, store: store)
        report(synced)
        report(other, uid: "BOARD2")
        await settle()
        XCTAssertEqual(syncer.syncState, .synced)
        XCTAssertEqual(store.activeProfile?.name, "Atlas")

        var shown = labels(await host(checklist(atlas, on: fleet)))
        XCTAssertTrue(shown.contains("Atlas"), "\(shown)")
        XCTAssertTrue(shown.contains("All 1 steps complete"), "\(shown)")
        shown = labels(await host(checklist(borealis, on: fleet)))
        XCTAssertTrue(shown.contains("Borealis"), "\(shown)")
        XCTAssertFalse(shown.contains("Atlas"), "\(shown)")
        XCTAssertTrue(shown.contains("0 of 1 steps done"), "\(shown)")
        XCTAssertTrue(shown.contains("Not synced while Board A is. Tap this board's rocket on the dashboard to sync"
                                     + " it."), "\(shown)")

        shown = labels(await host(line(under: synced, on: fleet)))
        XCTAssertTrue(shown.contains { $0.contains("Checklist complete") }, "\(shown)")
        shown = labels(await host(line(under: other, on: fleet)))
        XCTAssertTrue(shown.contains { $0.contains("Checklist 0/1") }, "\(shown)")
    }

    /// The board that is not synced says which one is, by the name My Devices
    /// has for it now, wherever its own state is shown.
    func testTheNewNameOfTheSyncedBoardIsOnEveryScreenOfTheOther() async throws {
        let fleet = fleet(knowing: ["BOARD1", "BOARD2"])
        rocket("Atlas", board: "BOARD1")
        let borealis = rocket("Borealis", board: "BOARD2")
        let synced = connect("TR-R-A", to: fleet), other = connect("TR-R-B", to: fleet)
        report(synced)
        report(other, uid: "BOARD2")
        await settle()
        XCTAssertTrue(syncer.isAttached(synced))

        let screens: [(name: String, view: AnyView)] = [
            ("the card", AnyView(NavigationStack { ActiveRocketHeader(device: other) })),
            ("its settings", AnyView(SettingsView(device: other))),
            ("the fin test", AnyView(ServoTestSheet(device: other))),
            ("the checklist", AnyView(checklist(borealis, on: fleet))),
        ]
        for screen in screens {
            let root = await host(screen.view)
            for name in ["Bench 2", "Bench 3"] {
                fleet.knownDevices.setName(name, for: "BOARD1", pusher: nil)
                await settle()
                XCTAssertTrue(root.labels.contains { $0.contains(BoardText.notSynced(board: name)) },
                              "\(screen.name), \(name): \(root.labels)")
            }
        }
    }

    /// The dashboard has no line under a board that has not said which one it
    /// is, or is in no rocket, whatever the active rocket is: its telemetry
    /// would tick that rocket's steps.
    func testABoardInNoRocketHasNoChecklist() async throws {
        let atlas = rocket("Atlas")
        store.setActive(atlas)
        let board = board()
        let fleet = fleet(of: board)
        var shown = labels(await host(line(under: board, on: fleet)))
        XCTAssertEqual(shown, [], "it has not said which board it is")
        report(board)
        shown = labels(await host(line(under: board, on: fleet)))
        XCTAssertEqual(shown, [], "it is in no rocket")
        // The active rocket's own list, opened from its page, is not read by it.
        shown = labels(await host(checklist(atlas, on: fleet)))
        XCTAssertTrue(shown.contains("Atlas"), "\(shown)")
        XCTAssertTrue(shown.contains("Not connected"), "\(shown)")

        store.moveBoard("BOARD1", to: atlas)
        shown = labels(await host(line(under: board, on: fleet)))
        XCTAssertTrue(shown.contains { $0.contains("Checklist 0/1") }, "\(shown)")
        shown = labels(await host(checklist(atlas, on: fleet)))
        XCTAssertTrue(shown.contains(ActiveRocketSyncer.readingText), "\(shown)")
    }

    /// A base station's is that of the board it follows, once it has heard it,
    /// and not the active rocket's.
    func testABaseStationsPreflightIsOfTheRocketItFollows() async throws {
        let fleet = fleet(knowing: [])
        let atlas = rocket("Atlas", board: "BOARD1"), borealis = rocket("Borealis", board: "BOARD2")
        store.setActive(borealis)
        connectBaseStation(to: fleet)
        let station = try XCTUnwrap(fleet.activeDevice)
        know("BOARD1", "Board A", id: 1, in: fleet)
        var opened: [UUID] = []
        func line() -> some View { self.line(under: station, on: fleet) { opened.append($0.rocketId) } }
        var shown = labels(await host(line()))
        XCTAssertEqual(shown, [], "it follows nobody")
        station.focusRocketID = 1
        shown = labels(await host(line()))
        XCTAssertEqual(shown, [], "it has not heard that one yet")

        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":16,"h":1}"#)
        var root = await host(line())
        XCTAssertTrue(labels(root).contains { $0.contains("Checklist complete") }, "\(labels(root))")
        try press("Checklist complete", in: root)
        XCTAssertEqual(opened, [atlas])
        shown = labels(await host(checklist(atlas, on: fleet)))
        XCTAssertTrue(shown.contains("Can't be checked over a base station"), "\(shown)")
        shown = labels(await host(checklist(borealis, on: fleet)))
        XCTAssertTrue(shown.contains("Not connected"), "\(shown)")

        // An edit that no board has got: the line shows it as well.
        store.edit(atlas) { $0.pyro1Enabled = true }
        root = await host(line())
        XCTAssertTrue(labels(root).contains { $0.contains("Checklist 0/1") }, "\(labels(root))")
        shown = labels(await host(checklist(atlas, on: fleet)))
        XCTAssertTrue(shown.contains("Waiting to send: Pyro."), "\(shown)")
    }

    /// A rocket's settings are edited with its checklist open and nothing
    /// connected: the tick goes at once, with what is missing, and it is
    /// written down.
    func testAnEditTakesTheSettingsTickOffWithNothingConnected() async throws {
        let atlas = rocket("Atlas", board: "BOARD1")
        let step = try XCTUnwrap(preflight.master.items.first)
        let seen = Date()
        preflight.record(PreflightObservation(verified: [step.id]), for: list(atlas), at: seen)
        let root = await host(checklist(atlas, on: fleet(of: board())))
        XCTAssertTrue(labels(root).contains("All 1 steps complete"), "\(labels(root))")
        store.edit(atlas) { $0.pyro1Enabled = true }
        await settle()
        XCTAssertTrue(labels(root).contains("0 of 1 steps done"), "\(labels(root))")
        XCTAssertTrue(labels(root).contains("Waiting to send: Pyro. Was good \(PreflightClock.text(seen))."),
                      "\(labels(root))")
        XCTAssertEqual(preflight.config(for: list(atlas))?.lapsed, [step.id.uuidString: seen])

        // Sent since, by another screen: nobody has seen the step good again.
        store.delivered([.pyro], to: "BOARD1")
        await settle()
        XCTAssertTrue(labels(root).contains("Not good when last seen. Was good \(PreflightClock.text(seen))."),
                      "\(labels(root))")
    }

    /// The settings step's reasons are sentences already: none gets a second
    /// full stop, nor the one that ends in three.
    func testAReasonThatIsASentenceGetsNoSecondFullStop() async throws {
        let atlas = rocket("Atlas", board: "BOARD1")
        let step = try XCTUnwrap(preflight.master.items.first)
        let seen = Date()
        preflight.record(PreflightObservation(verified: [step.id]), for: list(atlas), at: seen)
        let board = board()
        board.tapAnswersWrites = false
        board.commandTap = { _, _ in }
        syncer.attach(device: board, store: store)
        report(board)
        let root = await host(checklist(atlas, on: fleet(of: board)))
        store.edit(atlas) { $0.pidKp = 0.2 }
        await settle()
        XCTAssertEqual(syncer.syncState, .sending([.pid]))
        XCTAssertTrue(labels(root).contains("Sending the rocket's settings to this board: PID gains... "
                                            + "Was good \(PreflightClock.text(seen))."), "\(labels(root))")
    }

    /// A board is moved back into the rocket where its open checklist is of. The
    /// list follows the sync there, though the board sends nothing more: that
    /// was done with the rocket it left, and says nothing new when it is done
    /// with this one.
    func testAnOpenChecklistFollowsTheSyncOfABoardMovedIntoItsRocket() async throws {
        let board = board()
        rocket("Atlas", board: "BOARD1")
        let borealis = rocket("Borealis")
        syncer.attach(device: board, store: store)
        report(board)
        let root = await host(checklist(ChecklistID(rocketId: borealis, unitID: "BOARD1"), on: fleet(of: board)))
        XCTAssertEqual(syncer.syncState, .synced)
        XCTAssertTrue(labels(root).contains("Not connected"), "\(labels(root))")

        store.moveBoard("BOARD1", to: borealis)
        await settle()
        XCTAssertEqual(syncer.syncState, .synced)
        XCTAssertTrue(labels(root).contains("All 1 steps complete"), "\(labels(root))")
        XCTAssertEqual(preflight.config(for: list(borealis))?.verified.count, 1)
    }

    /// Two boards of one rocket are connected. Each open list is its own
    /// board's, whichever has its settings synced, and goes on with it alone.
    func testAnOpenChecklistStaysWithItsBoardOfTwo() async throws {
        let log = logging()
        let atlas = rocket("Atlas", board: "BOARD1")
        store.moveBoard("BOARD2", to: atlas)
        let main = ChecklistID(rocketId: atlas, unitID: "BOARD1"), backup = ChecklistID(rocketId: atlas, unitID: "BOARD2")
        let fleet = fleet(knowing: ["BOARD1", "BOARD2"])
        func connected(_ uid: String, logs: Bool) -> BLEDevice {
            let board = connect("TR-R-Test", to: fleet)
            board.receive(report: "config_identity", ["uid": uid])
            board.receive(#"{"st":"READY","fs":\#(logs ? 80 : 16)}"#)
            return board
        }
        let first = connected("BOARD1", logs: false), second = connected("BOARD2", logs: true)
        let root = await host(checklist(main, on: fleet))
        let other = await host(checklist(backup, on: fleet))
        XCTAssertEqual(verified(main), [])
        XCTAssertEqual(verified(backup), [log])
        for board in [second, first] {
            fleet.makeActive(board)
            await settle()
            XCTAssertEqual(verified(main), [])
            XCTAssertEqual(preflight.config(for: backup)?.lapsed ?? [:], [:])
        }

        drop(second, from: fleet)
        first.receive(#"{"st":"READY","fs":80}"#)
        await settle()
        XCTAssertEqual(verified(main), [log])
        XCTAssertFalse(labels(root).contains { $0.contains("Not connected") }, "\(labels(root))")
        XCTAssertTrue(labels(other).contains { $0.hasSuffix("\u{00B7} Not connected") }, "\(labels(other))")
    }

    /// A checklist opened before the board has said which one it is: its frames
    /// are nobody's until then, and its rocket's from then on.
    func testAnOpenChecklistReadsABoardOnceItSaysWhichItIs() async throws {
        let log = logging()
        let atlas = rocket("Atlas", board: "BOARD1"), borealis = rocket("Borealis", board: "BOARD2")
        let fleet = fleet(knowing: [])
        let board = connect("TR-R-Test", to: fleet)
        board.receive(#"{"st":"READY","fs":80}"#)
        let root = await host(checklist(borealis, on: fleet))
        XCTAssertTrue(labels(root).contains("Not connected"), "\(labels(root))")

        board.receive(report: "config_identity", ["uid": "BOARD2"])
        await settle()
        XCTAssertEqual(verified(borealis), [log])
        XCTAssertEqual(verified(atlas), [])
    }

    /// Which board has the ID a base station follows is My Devices' to say, and
    /// it can get to know a board, or give it another ID, between two frames.
    func testAnOpenChecklistLooksUpTheBoardOnTheFollowedIDAgain() async throws {
        let log = logging()
        let atlas = rocket("Atlas", board: "BOARD1")
        let fleet = fleet(knowing: [])
        connectBaseStation(to: fleet)
        let station = try XCTUnwrap(fleet.activeDevice)
        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":64,"h":1}"#)
        // It counts as live for 3 s of real time, and the machine can stall for longer.
        station.remoteRockets.first?.lastSeen = .distantFuture
        let root = await host(checklist(atlas, on: fleet))
        XCTAssertTrue(labels(root).contains("Not connected"), "\(labels(root))")

        know("BOARD1", "Board A", id: 1, in: fleet)
        await settle()
        XCTAssertEqual(verified(atlas), [log])
        XCTAssertFalse(labels(root).contains { $0.contains("Not connected") }, "\(labels(root))")
        know("BOARD1", "Board A", id: 4, in: fleet)
        await settle()
        XCTAssertTrue(labels(root).contains { $0.hasSuffix("\u{00B7} Not connected") }, "\(labels(root))")
    }

    /// What My Devices calls a board, and which board it is, is learned at any
    /// time: the row goes by it at once.
    func testWhatMyDevicesLearnsOfABoardChangesWhatItIsYetToBeSent() async throws {
        let atlas = rocket("Atlas", board: "BOARD1")
        store.moveBoard("BOARD2", to: atlas)
        let fleet = fleet()
        know("BOARD1", "Board A", id: 1, in: fleet)
        know("BOARD2", "Board B", id: 2, in: fleet)
        let root = await host(checklist(atlas, on: fleet))
        store.edit(atlas) { $0.pidKp = 0.4 }
        store.delivered([.pid], to: "BOARD2")
        await settle()
        XCTAssertTrue(labels(root).contains("Waiting to send: PID gains."), "\(labels(root))")
        XCTAssertTrue(labels(root).contains("Board A"), "\(labels(root))")

        know("BOARD1", "Booster", id: 1, in: fleet)
        await settle()
        XCTAssertTrue(labels(root).contains("Booster"), "\(labels(root))")
        // It is a Beetle, which has no fins to steer.
        fleet.knownDevices.deviceDidReportFlightComputer(unitID: "BOARD1", fcFirmware: "", fcBoard: "M3",
                                                         ocBoard: nil)
        await settle()
        XCTAssertFalse(labels(root).contains { $0.contains("Waiting to send") }, "\(labels(root))")
        XCTAssertTrue(labels(root).contains("Not connected"), "\(labels(root))")
    }

    /// Why a base station is not read is about the boards on the ID it follows
    /// and the rockets they are in. Both change on the phone, with no new frame:
    /// the sentence on the checklist comes and goes with them.
    func testTheReasonOnAnOpenChecklistGoesWithTheBoardsOnTheID() async throws {
        let atlas = rocket("Atlas", board: "BOARD1")
        let fleet = fleet(knowing: [])
        know("BOARD1", "Board A", id: 1, in: fleet)
        let station = connect("TR-B-Test", to: fleet)
        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":64,"h":1,"dup":1}"#)
        let root = await host(checklist(atlas, on: fleet))
        func says(_ there: Bool, _ because: String, line: UInt = #line) async {
            await settle()
            XCTAssertEqual(labels(root).contains(PreflightChecklist.pausedSharedNumber(rocketID: 1)), there,
                           because, line: line)
        }
        await says(false, "its network is not read yet")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        await says(true, "it is read")
        store.unassignBoard("BOARD1")
        await says(false, "the board is in no rocket")
        store.moveBoard("BOARD1", to: atlas)
        await says(true, "it is back in Atlas")
        know("BOARD1", "Board A", id: 5, in: fleet)
        await says(false, "it has another ID")
        know("BOARD1", "Board A", id: 1, in: fleet)
        await says(true, "it has the old one again")
        fleet.setFocus(baseStation: station, rocketID: 2)
        await says(true, "which board the base station follows says nothing about this one")
        XCTAssertEqual(preflight.config(for: list(atlas))?.hasRunState ?? false, false)
    }

    /// And with the name that is relayed: none at first, then one that no board
    /// has.
    func testTheReasonOnAnOpenChecklistGoesWithTheRelayedName() async throws {
        let log = logging()
        let atlas = rocket("Atlas", board: "BOARD1")
        let fleet = fleet(knowing: [])
        know("BOARD1", "Board A", id: 1, in: fleet)
        know("BOARD2", "Board B", id: 1, in: fleet)
        connectBaseStation(to: fleet)
        let station = try XCTUnwrap(fleet.activeDevice)
        station.receive(#"{"rid":1,"st":"READY","fs":64,"h":1}"#)
        let root = await host(checklist(atlas, on: fleet))
        let notHeard = PreflightChecklist.nameNotHeard(rocketID: 1)
        let two = PreflightChecklist.pausedTwoBoards(rocketID: 1)
        func reasons() -> Set<String> { root.labels.intersection([notHeard, two]) }
        XCTAssertEqual(reasons(), [notHeard])
        station.receive(#"{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}"#)
        await settle()
        XCTAssertEqual(reasons(), [two])
        fleet.setFocus(baseStation: station, rocketID: 2)
        await settle()
        XCTAssertEqual(reasons(), [two], "it is still heard, though another board is followed")
        fleet.setFocus(baseStation: station, rocketID: 1)
        await settle()
        XCTAssertEqual(reasons(), [two])
        XCTAssertEqual(verified(atlas), [])

        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":64,"h":1}"#)
        await settle()
        XCTAssertEqual(reasons(), [])
        XCTAssertEqual(verified(atlas), [log])
    }

    /// The sentence in the dashboard's slot, too: of three boards on the ID only
    /// Atlas's misses a line.
    func testTheSentenceUnderABaseStationGoesWithTheBoardsOnTheID() async throws {
        let atlas = rocket("Atlas", board: "BOARD1")
        let fleet = fleet(knowing: [])
        for unit in ["BOARD1", "BOARD2", "BOARD3"] { know(unit, "TinkerRocket", id: 1, in: fleet) }
        let station = connect("TR-B-Test", to: fleet)
        station.receive(#"{"rid":1,"run":"TinkerRocket","st":"READY","fs":64,"h":1}"#)
        let root = await host(line(under: station, on: fleet))
        let why = PreflightChecklist.pausedTwoBoards(rocketID: 1)
        func says(_ shown: Set<String>, _ because: String, line: UInt = #line) async {
            await settle()
            XCTAssertEqual(root.labels, shown, because, line: line)
        }
        await says([], "its network is not read yet")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        await says([why], "it is read")
        store.unassignBoard("BOARD1")
        await says([], "none of the three is in a rocket")
        store.moveBoard("BOARD1", to: atlas)
        await says([why], "one is back in Atlas")
        know("BOARD1", "TinkerRocket", id: 5, in: fleet)
        await says([], "that one has another ID")
        know("BOARD1", "TinkerRocket", id: 1, in: fleet)
        await says([why], "it has the old one again")
        fleet.setFocus(baseStation: station, rocketID: 9)
        await says([], "the base station follows another board")
    }

    /// The dashboard's line goes by what a board is yet to be sent, too, and
    /// takes the tick off with no checklist open.
    func testTheLineTakesTheSettingsTickOff() async throws {
        let atlas = rocket("Atlas", board: "BOARD1")
        let step = try XCTUnwrap(preflight.master.items.first)
        let seen = Date()
        preflight.record(PreflightObservation(verified: [step.id]), for: list(atlas), at: seen)
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        station.receive(#"{"rid":1,"run":"Board A","st":"READY","fs":64,"h":1}"#)
        let root = await host(line(under: station, on: fleet))
        XCTAssertTrue(labels(root).contains { $0.contains("Checklist complete") }, "\(labels(root))")
        store.edit(atlas) { $0.pyro1Enabled = true }
        await settle()
        XCTAssertTrue(labels(root).contains { $0.contains("Checklist 0/1") }, "\(labels(root))")
        XCTAssertEqual(preflight.config(for: list(atlas))?.lapsed, [step.id.uuidString: seen])
    }

    /// The board is yet to be sent the first edit, so the second one changes the
    /// rocket's settings and nothing else. The steps go by it at once.
    func testThePyroStepsOfAnOpenChecklistGoByTheLastEdit() async throws {
        let cont = PreflightItem.auto(.pyroContinuity)
        preflight.addMasterItem(cont)
        let atlas = rocket("Atlas", board: "BOARD1")
        let board = board()
        report(board)
        let root = await host(checklist(atlas, on: fleet(of: board)))
        XCTAssertTrue(labels(root).contains(PreflightChecklist.pyroNotKnown), "\(labels(root))")
        store.edit(atlas) { $0.pyro1Enabled = true }
        await settle()
        XCTAssertTrue(labels(root).contains("Ch 1 not read"), "\(labels(root))")

        let boards = store.boards, none = "No pyro channels enabled"
        store.edit(atlas) { $0.pyro1Enabled = false }
        await settle()
        XCTAssertEqual(store.boards, boards)
        XCTAssertFalse(labels(root).contains("Ch 1 not read"), "\(labels(root))")
        XCTAssertTrue(labels(root).contains(none), "\(labels(root))")
        XCTAssertEqual(preflight.config(for: list(atlas))?.notApplicable, [cont.id.uuidString: none])
        store.edit(atlas) { $0.pyro1Enabled = true }
        await settle()
        XCTAssertTrue(labels(root).contains("Ch 1 not read"), "\(labels(root))")
        XCTAssertEqual(preflight.config(for: list(atlas))?.notApplicable, [:])
    }

    /// Under the steps, when the app checks one of them.
    func testTheChecklistSaysWhenTheAppTicksAStepAndWhenNot() async throws {
        let atlas = rocket("Atlas")
        let note = "Steps marked “auto” are verified by the app, not by hand. Once seen good they stay ticked until you "
            + "reset. A tick with only an outline is held: it was seen good, and the app cannot look right now. "
            + "If the rocket reports one bad while it is on the pad, its tick comes off. “Board settings confirmed” also "
            + "comes off when the board still has to be sent a setting."
        let root = await host(checklist(atlas, on: fleet(knowing: [])))
        XCTAssertTrue(root.labels.contains(note), "\(root.labels)")
        XCTAssertTrue(note.contains("“\(PreflightItemKind.settingsSynced.defaultTitle)”"), "the step's own name")
    }

    /// Offered on an empty list, and only there. Nothing is added unasked.
    func testAnEmptyChecklistOffersTheStarterList() async throws {
        let atlas = rocket("Atlas"), borealis = rocket("Borealis")
        // As the app does at its start: from then on a rocket has the steps its list says.
        preflight.migrateToStepMenu(rocketIds: [])
        preflight.addStep(PreflightItem(title: "Wadding"), to: list(borealis))
        XCTAssertEqual(preflight.effectiveItems(for: list(atlas)), [])
        let root = await host(checklist(atlas, on: fleet(knowing: [])))
        XCTAssertTrue(root.buttons.isSuperset(of: ["Use the Starter List", "Add Steps", "Copy Another Checklist"]), "\(root.buttons)")
        XCTAssertEqual(preflight.effectiveItems(for: list(atlas)), [])

        try await root.tap("Use the Starter List")
        await settle()
        XCTAssertEqual(preflight.effectiveItems(for: list(atlas)).map(\.title), PreflightStarter.steps.map(\.title))
        XCTAssertTrue(root.labels.contains { $0.contains("0 of 10 steps done") }, "\(root.labels)")
        XCTAssertTrue(root.buttons.isDisjoint(with: ["Use the Starter List", "Copy Another Checklist"]), "\(root.buttons)")
        // The settings step in the Step Menu is the one that is used.
        XCTAssertEqual(preflight.master.items.filter { $0.kind == .settingsSynced }.count, 1)
    }

    /// Seen good and not to be seen now is not the same as good now.
    func testAHeldTickIsDrawnAsOne() async throws {
        let atlas = rocket("Atlas")
        let step = preflight.effectiveItems(for: list(atlas))[0]
        preflight.record(PreflightObservation(verified: [step.id]), for: list(atlas))
        let root = await host(checklist(atlas, on: fleet(knowing: [])))
        XCTAssertTrue(root.labels.contains { $0.contains("Held, verified ") && $0.contains("Not connected") }, "\(root.labels)")
        XCTAssertFalse(root.labels.contains { $0.hasPrefix("Verified") }, "\(root.labels)")
    }

    /// The main in the wrong unit: said on the list, from the rocket's own
    /// numbers, with no link.
    func testTheChecklistPointsOutAMainAboveTheExpectedApogee() async throws {
        let atlas = rocket("Atlas")
        func line() -> String? { root.labels.first { $0.contains("set above the expected apogee") } }
        let root = await host(checklist(atlas, on: fleet(knowing: [])))
        XCTAssertNil(line())
        store.edit(atlas, own: [.pyro]) {
            $0.pyro2Enabled = true
            $0.pyro2TriggerMode = PyroTriggerRule.modeAltitudeOnDescent
            $0.pyro2TriggerValue = 2000
        }
        await settle()
        XCTAssertEqual(line()?.hasPrefix("CH2 is set above"), true, "\(root.labels)")
        store.updateRocket(atlas) { $0.apogeeAglFt = 9000 }
        await settle()
        XCTAssertNil(line(), "the rocket flies higher")
    }

    /// The step on every rocket's list, after the settings one.
    private func logging() -> String {
        let step = PreflightItem.auto(.loggingActive)
        preflight.addMasterItem(step)
        return step.id.uuidString
    }

    /// The checklist of a rocket's one board (the first, by hardware ID).
    private func list(_ rocketId: UUID) -> ChecklistID {
        ChecklistID(rocketId: rocketId, unitID: store.boards(in: rocketId).first)
    }

    /// The steps that are ticked on a rocket's list.
    private func verified(_ rocketId: UUID) -> [String] { verified(list(rocketId)) }

    private func verified(_ list: ChecklistID) -> [String] {
        (preflight.config(for: list)?.verified.keys).map(Array.init) ?? []
    }

    /// A rocket's checklist, whatever is connected in `fleet`.
    private func checklist(_ rocketId: UUID, on fleet: BLEFleet) -> some View {
        checklist(list(rocketId), on: fleet)
    }

    private func checklist(_ list: ChecklistID, on fleet: BLEFleet) -> some View {
        NavigationStack { PreflightChecklistView(list: list) }.environmentObject(fleet)
    }

    /// The dashboard's line under a connected device.
    private func line(under device: BLEDevice, on fleet: BLEFleet,
                      open: @escaping (ChecklistID) -> Void = { _ in }) -> some View {
        PreflightAdvisoryRow(device: device, onTap: open).environmentObject(fleet)
    }

    // MARK: - The dashboard's rocket card

    /// It says the rocket of its own board, whichever one is being synced, and
    /// checks that rocket's flight stabilization.
    func testARocketCardIsOfTheBoardOnScreen() async throws {
        let synced = board(), other = board()
        rocket("Atlas", board: "BOARD1")
        store.edit(rocket("Borealis", board: "BOARD2")) { $0.flightStabilizationEnabled = true }
        syncer.attach(device: synced, store: store)
        for (device, uid) in [(synced, "BOARD1"), (other, "BOARD2")] {
            report(device, uid: uid)
            device.receive(report: "config_guid")
        }
        await settle()
        XCTAssertEqual(store.activeRocket?.name, "Atlas")

        let flightStabilizationOff = try XCTUnwrap(FlightStabilizationStateCheck.rocketOff.message)
        var shown = labels(await host(NavigationStack { ActiveRocketHeader(device: synced) })).joined(separator: "\n")
        XCTAssertTrue(shown.contains("Atlas"), shown)
        XCTAssertFalse(shown.contains(flightStabilizationOff), shown)
        shown = labels(await host(NavigationStack { ActiveRocketHeader(device: other) })).joined(separator: "\n")
        XCTAssertTrue(shown.contains("Borealis"), shown)
        XCTAssertFalse(shown.contains("Atlas"), shown)
        XCTAssertTrue(shown.contains(flightStabilizationOff), shown)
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

    /// The magnetometer is calibrated with the rocket around the board. In
    /// another one that is to be done again. The card goes by what the board
    /// says it has, never by the phone's copy, and says nothing before it has.
    func testTheRocketCardSaysWhenTheCalibrationIsFromAnotherRocket() async throws {
        let board = board()
        let atlas = rocket("Atlas", board: "BOARD1"), borealis = rocket("Borealis")
        report(board)
        store.saveMagCal(MagCalData(offsetX: 0, offsetY: 0, offsetZ: 0, fieldR_uT: 48, residualUT: 1,
                                    calibratedOnUnitID: "BOARD1", calibratedAt: Date(), rocketId: atlas), for: "BOARD1")
        let root = await host(NavigationStack { ActiveRocketHeader(device: board) })
        XCTAssertFalse(root.labels.contains { $0.contains("Calibrated") }, "\(root.labels)")
        func boardSays(_ subType: MagCalSubType) {
            var frame = [UInt8](repeating: 0, count: 1 + 36)   // MagCalStatusData, with no offset
            frame[0] = 0xCA
            frame[1 + 4] = subType.rawValue
            board.handleFileOpsFrame(Data(frame))
        }
        boardSays(.applied)
        for (rocket, note) in [(atlas, "Mag Calibrated"), (borealis, "Mag Calibrated in Another Rocket"), (atlas, "Mag Calibrated")] {
            store.moveBoard("BOARD1", to: rocket)
            await settle()
            XCTAssertTrue(root.labels.contains { $0.contains(", \(note), ") }, "\(root.labels)")
        }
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
        XCTAssertEqual(root.labels, ["Current Rocket, Atlas, Board A · Mantis, Reading this board's settings..."])

        syncer.attach(device: board, store: store)
        await settle()
        let shown = root.labels.joined(separator: "\n")
        XCTAssertTrue(shown.contains("Flight Stabilization • RunCam • Pyro: None Enabled"), shown)
        XCTAssertFalse(shown.contains("Flight stabilization is"), shown)

        // The channels that are on, by name (#2157).
        store.edit(try XCTUnwrap(store.rocketOfBoard("BOARD1"))) { $0.pyro1Enabled = true; $0.pyro3Enabled = true }
        await settle()
        XCTAssertTrue(root.labels.joined(separator: "\n").contains("RunCam • Pyro: CH1, CH3"), "\(root.labels)")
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
        func saved() -> Set<String> { root.labels.filter { $0.hasPrefix("Saved to Atlas") } }

        try await root.open(.control)
        XCTAssertEqual(saved(), [])
        try await root.type("30", over: "333")
        XCTAssertEqual(store.settings(of: atlas)?.servoHz, 30)
        XCTAssertEqual(saved(), [], "refused")
        try await root.turn("Velocity Gain Scheduling", on: false)
        XCTAssertEqual(saved(), ["Saved to Atlas. Also sent to Twin when it next connects."])
        try await root.open(.pyro)
        let page = try await root.openChannel(1)
        try await page.turn("Enabled", on: true)
        try await page.tap("Save")
        await root.waitForNoSheet()
        XCTAssertEqual(saved(), ["Saved to Atlas. Also sent to Twin and Spare when they next connect."])

        // One board is synced at a time: the next one waits, connected or not.
        report(connect("TR-R-Test", to: fleet), uid: "BOARD2")
        await settle()
        XCTAssertTrue(syncer.isAttached(board))
        XCTAssertEqual(saved(), ["Saved to Atlas. Also sent to Board A once you tap its rocket on the dashboard. Also "
                                 + "sent to Spare when it next connects."])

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
        try await root.open(.control)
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

    /// The link drops while a number is typed, and comes back as a new device,
    /// which says only a moment later which board it is. The number is the
    /// rocket's then, and the board is to have it. The board put in another
    /// rocket with the link gone, neither gets it.
    func testWhatIsHalfTypedWhenTheLinkDropsIsKept() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas", board: "BOARD1"), borealis = rocket("Borealis")
        store.edit(borealis) { $0.servoHz = 50 }
        var board = connect("TR-R-Test", to: fleet)
        let link = try XCTUnwrap(board.peripheralID)
        board.fcBoardRev = "V10"
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        try await root.open(.control)
        var written: [UInt8] = []
        /// The board is back, and has yet to say which one it is.
        func isBack() async {
            board = connect("TR-R-Test", to: fleet, link: link)
            board.fcBoardRev = "V10"
            board.commandTap = { command, _ in written.append(command) }
            await settle()
            XCTAssertTrue(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
            XCTAssertFalse(root.labels.contains { $0.hasPrefix("Saved to") }, "no other board: \(root.labels)")
        }

        try await root.type("100", over: "333", leave: false)
        drop(board, from: fleet)
        await settle()
        XCTAssertTrue(root.fields.contains("100"), "\(root.fields)")
        await isBack()
        XCTAssertEqual(store.settings(of: atlas)?.servoHz, 100)
        XCTAssertTrue(store.owed(to: "BOARD1").contains(.servo))
        report(board)
        await settle()
        XCTAssertTrue(root.fields.contains("100"), "\(root.fields)")
        XCTAssertEqual(store.settings(of: atlas)?.servoHz, 100)
        XCTAssertTrue(written.contains(12), "\(written)")

        try await root.type("120", over: "100", leave: false)
        drop(board, from: fleet)
        await settle()
        store.moveBoard("BOARD1", to: borealis)
        await isBack()
        report(board)
        await settle()
        XCTAssertTrue(root.fields.contains("50"), "\(root.fields)")
        XCTAssertEqual(store.settings(of: atlas)?.servoHz, 100)
        XCTAssertEqual(store.settings(of: borealis)?.servoHz, 50)
    }

    /// The link drops again before the board has said which one it is. It has
    /// what it had: a Beetle no fins and no camera to set.
    func testABoardKeepsItsOwnPagesWhenTheLinkDropsAgain() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas", board: "BOARD1")
        var board = connect("TR-R-Test", to: fleet)
        let link = try XCTUnwrap(board.peripheralID)
        board.fcBoardRev = "M3"
        fleet.knownDevices.deviceDidReportFlightComputer(unitID: "BOARD1", fcFirmware: "", fcBoard: "M3", ocBoard: nil)
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        XCTAssertEqual(root.groups, [.pyro, .recovery, .calibration, .battery, .sensors])
        drop(board, from: fleet)
        await settle()
        board = connect("TR-R-Test", to: fleet, link: link)
        await settle()
        XCTAssertTrue(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
        drop(board, from: fleet)
        await settle()
        XCTAssertEqual(root.groups, [.pyro, .recovery, .calibration, .battery, .sensors])
    }

    /// Until the board is known to have its rocket's settings there are none to
    /// change: the screen says that they are being read.
    func testTheSettingsWaitForTheBoard() async throws {
        let board = board()
        rocket("Atlas", board: "BOARD1")
        syncer.attach(device: board, store: store)
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config_identity", ["uid": "BOARD1"])
        await settle()
        XCTAssertFalse(syncer.isMatched(board))
        let root = await host(SettingsView(device: board))
        XCTAssertTrue(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
        XCTAssertEqual(root.groups, [.recovery, .calibration], "the app's own, and the board's own")

        report(board)
        await settle()
        XCTAssertTrue(syncer.isMatched(board))
        XCTAssertFalse(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
        XCTAssertTrue(root.groups.contains(.pyro), "\(root.labels)")
        try await root.open(.sensors)
        XCTAssertTrue(root.labels.contains { $0.contains("IMU") }, "\(root.labels)")
    }

    /// Said at the top until it is saved. A base station's have nothing of a
    /// rocket that could be changed.
    func testTheSettingsSayWhenAChangeIsNotSaved() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas", board: "BOARD1")
        let board = connect("TR-R-Test", to: fleet), station = connectBaseStation(to: fleet)
        report(board)
        await settle()
        let folder = directory.appendingPathComponent("rockets/RocketSettings").path
        func phoneIsFull(_ full: Bool) {
            try? FileManager.default.setAttributes([.posixPermissions: full ? 0o500 : 0o700], ofItemAtPath: folder)
        }
        defer { phoneIsFull(false) }
        for (device, says) in [(board, true), (station, true), (station, false)] {
            if !says { drop(board, from: fleet) }
            let root = await host(SettingsView(device: device).environmentObject(fleet))
            XCTAssertFalse(root.labels.contains(BoardText.changesUnsaved), "\(root.labels)")
            phoneIsFull(true)
            store.edit(atlas) { $0.pidKp += 0.1 }
            await settle()
            XCTAssertTrue(store.changesUnsaved)
            XCTAssertEqual(root.labels.contains(BoardText.changesUnsaved), says, "\(root.labels)")
            if says {
                XCTAssertLessThan(try root.element(BoardText.changesUnsaved).accessibilityFrame.minY,
                                  try root.element("Current Rocket").accessibilityFrame.minY)
            }
            phoneIsFull(false)
            store.saveAgain()
            await settle()
            XCTAssertFalse(root.labels.contains(BoardText.changesUnsaved), "\(root.labels)")
        }
    }

    /// Which rocket it is in, and below that what is the board's own.
    func testTheSettingsOfABoardInNoRocket() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas")
        let board = connect("TR-R-Test", to: fleet)
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        let own = ["Calibration", "Radio Link", "Network", "Firmware"]
        for power in [BoardPower.on, .off] {
            board.receive(power.rawValue)
            await settle()
            XCTAssertTrue(root.labels.isSuperset(of: ["Which rocket is Board A in?", BoardText.noRocket] + own),
                          "\(root.labels)")
            XCTAssertEqual(root.groups, [.calibration], "\(root.labels)")
            try await root.open(.calibration)
            XCTAssertEqual(root.labels.contains("Power on the flight computer to run calibrations."), power == .off,
                           "\(root.labels)")
            try await root.goBack()
        }

        board.receive(BoardPower.on.rawValue)
        try await root.pick("Atlas", menu: 1)   // under Display Units
        try await root.tap("Fly Here")
        await settle(0.5)
        XCTAssertTrue(root.labels.isSuperset(of: ["Current Rocket", "Recovery", "Calibration"]), "\(root.labels)")
        XCTAssertTrue(root.groups.contains(.pyro))
    }

    /// Its settings say it as the question over the dashboard does: it has none
    /// that it could keep.
    func testTheSettingsOfABoardThatWasErasedSaySo() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas", board: "BOARD1")
        store.unassignBoard("BOARD1", reason: .erased)
        let board = connect("TR-R-Test", to: fleet)
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        XCTAssertTrue(root.labels.isSuperset(of: ["Which rocket is Board A in?", BoardText.erased(rocket: "Atlas")]),
                      "\(root.labels)")
        XCTAssertFalse(root.labels.contains(BoardText.noRocket), "\(root.labels)")
    }

    /// With only the base station connected, its settings show with and without
    /// an active rocket, and they are all that shows (user 2026-12-28): no rocket
    /// is named there, not that of the board its radio follows either, and none of
    /// a rocket's settings. Where they would be it says how to get at them.
    func testABaseStationsSettingsAreItsOwn() async throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        store.setActive(nil)
        let root = await host(SettingsView(device: station).environmentObject(fleet))
        let atlas = rocket("Atlas", board: "BOARD1")
        store.edit(atlas, own: Set(ConfigGroup.allCases)) { _ in }
        for active in [nil, atlas] {
            store.setActive(active)
            await settle()
            XCTAssertTrue(root.labels.isSuperset(of: ["Network", "Radio Link", "Rocket", "Firmware",
                                                      SettingsCopy.notConnected(heard: true)]),
                          "\(root.labels)")
            XCTAssertTrue(root.labels.isDisjoint(with: ["Atlas", BoardText.unassigned, "Current Rocket", "Summary",
                                                        "Control mode", "Camera", "Transmit Slots"]), "\(root.labels)")
            XCTAssertEqual(root.groups, [])
        }
    }

    /// Both boards are on one page (user, 2026-12-28), whichever one it was
    /// opened for, and one that connects while it is open comes onto it. One
    /// whose link drops stays.
    func testBothBoardsAreOnOnePage() async throws {
        let fleet = fleet(knowing: ["BOARD1", "BASE1"])
        rocket("Atlas", board: "BOARD1")
        let board = connect("TR-R-Test", to: fleet)
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        let alone = [SettingsCopy.connectBaseStation, "LoRa Telemetry", "Current Rocket"]
        XCTAssertTrue(root.labels.isSuperset(of: alone), "\(root.labels)")
        XCTAssertFalse(root.labels.contains { $0.hasPrefix("Base Station") }, "\(root.labels)")

        let station = connect("TR-B-Test", to: fleet)
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        station.receive(#"{"type":"config","lf":918.2,"lsf":8,"lbw":250.0,"lcr":5,"lpw":12,"lhd":true}"#)
        await settle()
        let both = root.labels
        XCTAssertFalse(both.contains(SettingsCopy.connectBaseStation), "\(both)")
        XCTAssertTrue(both.isSuperset(of: ["Frequency, 918.20 MHz", "Frequency Scan", "LoRa Telemetry", "Current Rocket",
                                           "Rocket, Not Reported", "Base Station, Not Reported"]), "\(both)")
        XCTAssertTrue(root.groups.contains(.pyro))

        let same = await host(SettingsView(device: station).environmentObject(fleet))
        XCTAssertEqual(same.labels, both)
        drop(board, from: fleet)
        await settle()
        XCTAssertTrue(same.labels.contains("Current Rocket"), "\(same.labels)")
        XCTAssertTrue(same.groups.contains(.pyro), "saved to the rocket")
        try await same.tap("Rocket, Not Reported", disabled: true)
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
        await settle(0.5)
        XCTAssertEqual(asked(on: root), [], "closed, it stays away")
    }

    /// Links that are gone before the sheet is up, or while it comes and goes:
    /// the next connection is asked about all the same.
    func testABoardIsAskedAboutThoughItsLastLinkWasGoneAtOnce() async throws {
        let fleet = fleet(knowing: [])
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        for seconds in [0, 0, 0.02, 0.2, 0.5] {
            let board = connect("TR-R-Test", to: fleet)
            report(board)
            await settle(seconds)
            for _ in 0..<1000 where board.asked.isEmpty { await Task.yield() }
            drop(board, from: fleet)
        }
        report(connect("TR-R-Test", to: fleet))
        await waitForSheet("Hardware ID: BOARD1", on: root)
    }

    /// One that is set up and in no rocket: the top of its dashboard says so, and
    /// a tap there asks which one it is in. Nothing else opens that (user,
    /// 2026-12-30), whatever becomes of its rocket or its link meanwhile.
    func testWhichRocketABoardIsInIsAskedOnlyForATap() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas")
        let board = connect("TR-R-Test", to: fleet)
        report(board)
        await settle()
        let root = await host(NavigationStack { ActiveRocketHeader(device: board) }.modifier(BoardPrompts(fleet: fleet)))
        let question = "Which rocket is Board A in?"
        let top = try XCTUnwrap(root.buttons.first { $0.contains("Choose the rocket this board flies in.") },
                                "\(root.labels)")
        func nothingOpens(_ why: String, line: UInt = #line) async {
            await settle(0.5)
            XCTAssertEqual(asked(on: root), [], why, line: line)
        }
        await nothingOpens("it connected")
        try await root.tap(top)
        await waitForSheet(question, on: root)
        await close(root)
        report(board)
        await nothingOpens("it was closed")

        try await root.tap(top)
        await waitForSheet(question, on: root)
        store.moveBoard("BOARD1", to: atlas)
        await waitForSheet(nil, on: root)
        store.deleteRocket(atlas)
        await nothingOpens("it lost its rocket")

        try await root.tap(top)
        await waitForSheet(question, on: root)
        drop(board, from: fleet)
        await waitForSheet(nil, on: root)
        report(connect("TR-R-Test", to: fleet))
        await nothingOpens("it is a new connection")
    }

    /// Pyro settings that another phone set open nothing over the page (user,
    /// 2026-12-30): the settings line says so, with the button to choose.
    func testOtherPyroSettingsOpenNoSheetByThemselves() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas", board: "BOARD1")
        store.edit(atlas) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 1 }
        store.delivered(Set(ConfigGroup.allCases), to: "BOARD1")
        store.edit(atlas) { $0.pyro1TriggerValue = 2 }
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        report(connect("TR-R-Test", to: fleet), pyro: ["p1e": true, "p1v": 3.0])
        await settle(1)
        XCTAssertNotNil(syncer.pyroQuestion)
        XCTAssertNil(root.presentedViewController, "\(asked(on: root))")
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
            "1–254, unique within your network.",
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
    /// choice does, before the button that does it.
    func testWhichRocketSaysWhyItAsks() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas")
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        var board = connect("TR-R-Test", to: fleet)
        report(board)
        board.isChoosingRocket = true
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
            board.isChoosingRocket = true
            await waitForSheet(question, on: root)
            sheet = try XCTUnwrap(root.presentedViewController)
            XCTAssertTrue(sheet.labels.contains(why), "\(sheet.labels)")
            try await sheet.tap("Not Now")
            await waitForSheet(nil, on: root)
        }
    }

    /// The sheet goes with the link of the board it asks about. What was picked
    /// is not for the next one.
    func testTheRocketPickedForOneBoardIsNotForTheNext() async throws {
        let fleet = fleet(knowing: ["BOARD1", "BOARD2"])
        rocket("Atlas")
        let root = await host(Color.clear.modifier(BoardPrompts(fleet: fleet)))
        let first = connect("TR-R-Test", to: fleet), second = connect("TR-R-Test", to: fleet)
        report(first)
        report(second, uid: "BOARD2")
        second.receive(report: "config_identity", ["uid": "BOARD2", "un": "Board B"])
        first.isChoosingRocket = true
        await waitForSheet("Which rocket is Board A in?", on: root)
        try await XCTUnwrap(root.presentedViewController).pick("Atlas")
        drop(first, from: fleet)
        await waitForSheet(nil, on: root)
        second.isChoosingRocket = true
        await waitForSheet("Which rocket is Board B in?", on: root)
        try await XCTUnwrap(root.presentedViewController).tap("Fly Here", disabled: true)
        XCTAssertNil(store.rocketOfBoard("BOARD2"))
    }

    /// What there is about owner codes that nobody tapped for is on the page,
    /// with a button (user, 2026-12-30). That opens the rest.
    func testOwnerCodesAreALineOnThePage() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let root = await host(VStack { OwnerLines(fleet: fleet) }.modifier(BoardPrompts(fleet: fleet)))
        XCTAssertEqual(root.buttons, [])

        fleet.ownerLine = .askToProtect
        await settle()
        XCTAssertTrue(root.labels.isSuperset(of: [OwnerCopy.protectTitle, OwnerCopy.protectMessage]), "\(root.labels)")
        XCTAssertEqual(root.buttons, [OwnerCopy.protect, OwnerCopy.notNow])
        XCTAssertNil(root.presentedViewController)
        try await root.tap(OwnerCopy.notNow)
        XCTAssertEqual(root.buttons, [])
        XCTAssertEqual(fleet.owners.mode, .off)

        fleet.ownerLine = .damaged(board: "Bench 2", givenAgain: true)
        await settle()
        XCTAssertTrue(root.labels.contains(OwnerCopy.damaged(board: "Bench 2", givenAgain: true)), "\(root.labels)")
        try await root.tap("OK")
        XCTAssertEqual(root.buttons, [])

        fleet.codeNeeded = OwnerCodeRequest(id: UUID(), name: "Bench 2", isBaseStation: false, label: nil)
        await settle(0.5)
        XCTAssertTrue(root.labels.contains(OwnerCopy.enterIntro(board: "Bench 2")), "\(root.labels)")
        XCTAssertNil(root.presentedViewController)
        try await root.tap(OwnerCopy.enterCode)
        await waitForSheet(OwnerCopy.connect, on: root)
        await close(root)

        fleet.protectBoards()
        await waitForSheet(OwnerCopy.newCodeBody, on: root)
        await close(root)
        fleet.ownerLine = .newCode
        await settle(0.5)
        XCTAssertTrue(root.labels.contains(OwnerCopy.newCodeLine), "\(root.labels)")
        XCTAssertNil(root.presentedViewController)
        try await root.tap(OwnerCopy.showCode)
        await waitForSheet(OwnerCopy.newCodeBody, on: root)
        XCTAssertEqual(root.buttons, [])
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
        XCTAssertTrue(fleet.barDevice === second, "and the toolbar's screens are its own")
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

    func testAPyroChannelWaitsForTheLimits() async throws {
        let board = await stagingBoard()
        let root = await host(PyroChannelView(device: board, openedRocketId: nil, unitID: "BOARD1", channel: 1))
        XCTAssertTrue(labels(root).contains(ActiveRocketSyncer.readingText), "\(labels(root))")
        XCTAssertEqual(delayAndTilts(root), [])

        board.receive(report: "config_pyro_lim", ["p1te": 50])
        await settle()
        XCTAssertEqual(delayAndTilts(root), ["1.50", "50", "25"])
    }

    /// Firmware from before they were reported: the rocket keeps its own.
    func testAPyroChannelOpensOnceTheWaitForTheLimitsIsOver() async throws {
        let board = await stagingBoard()
        let root = await host(PyroChannelView(device: board, openedRocketId: nil, unitID: "BOARD1", channel: 1))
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
        try await root.open(.pyro)
        XCTAssertTrue(labels(root).contains(ActiveRocketSyncer.readingText), "\(labels(root))")
        XCTAssertFalse(labels(root).contains("CH1, 1.50s after launch"), "\(labels(root))")

        board.receive(report: "config_pyro_lim", ["p1te": 50])
        await settle()
        XCTAssertTrue(labels(root).contains("CH1, 1.50s after launch"), "\(labels(root))")
    }

    /// A flight computer that has no pyro settings stored brings the rocket
    /// none. The tab says so then, and one tap makes the channels as they are
    /// shown the rocket's. Not before: the out computer's copy, which is all
    /// there is while a flight computer does not answer, does not say so.
    func testThePyroTabOfABoardThatHasNoneStored() async throws {
        let board = board()
        let atlas = rocket("Atlas", board: "BOARD1")
        syncer.attach(device: board, store: store)
        report(board, pyro: ["src": "oc", "fnv": nil])
        await settle()
        for _ in 0..<3 {
            now += 1.25
            board.receive(BoardPower.on.rawValue)
            await settle()
        }
        let root = await host(SettingsView(device: board))
        try await root.open(.pyro)
        XCTAssertTrue(root.labels.contains("CH1, Disabled"), "\(root.labels)")
        let offer: Set = ["Not set yet: the flight computer has none stored. Changing one channel sets all four as"
                          + " shown.", "Use These Pyro Settings"]
        XCTAssertTrue(root.labels.isDisjoint(with: offer), "\(root.labels)")

        board.receive(report: "config_pyro", ["fnv": false])
        await settle()
        XCTAssertTrue(root.labels.isSuperset(of: offer), "\(root.labels)")
        XCTAssertFalse(store.owned(by: atlas).contains(.pyro))
        try await root.tap("Use These Pyro Settings")
        XCTAssertTrue(store.owned(by: atlas).contains(.pyro))
        XCTAssertTrue(root.labels.isDisjoint(with: offer), "\(root.labels)")
    }

    /// Of two flight computers, the one whose channel is opened is synced: the
    /// page waits for that.
    func testOpeningAPyroChannelOfABoardAttachesIt() async throws {
        let fleet = fleet(knowing: ["BOARD1", "BOARD2"])
        rocket("Atlas", board: "BOARD1")
        rocket("Borealis", board: "BOARD2")
        let first = connect("TR-R-Test", to: fleet), second = connect("TR-R-Test", to: fleet)
        report(first)
        report(second, uid: "BOARD2", pyro: ["p1e": true, "p1v": 2.5])
        await settle()
        XCTAssertTrue(syncer.isAttached(first))
        let root = await host(PyroChannelView(device: second, openedRocketId: nil, unitID: "BOARD2", channel: 1))
        XCTAssertEqual(delayAndTilts(root), [], "\(root.labels)")
        // As the dashboard does for the sheet it opens.
        fleet.openedLink = DashboardSheet.pyroChannel(1, second, unitID: "BOARD2").link(in: fleet, store: store)
        await settle()
        XCTAssertTrue(syncer.isAttached(second))
        XCTAssertEqual(delayAndTilts(root), ["2.5"], "\(root.labels)")
    }

    /// A flight computer that has none stored reports none. Save states all four
    /// channels as they are shown, and they are the rocket's from then on.
    func testSavingAPyroChannelSetsAllFour() async throws {
        let board = board()
        let atlas = rocket("Atlas", board: "BOARD1")
        syncer.attach(device: board, store: store)
        report(board, pyro: ["fnv": false])
        await settle()
        XCTAssertFalse(store.owned(by: atlas).contains(.pyro))
        let root = await host(PyroChannelView(device: board, openedRocketId: nil, unitID: "BOARD1", channel: 1))
        try await root.tap("Save")
        XCTAssertTrue(store.owned(by: atlas).contains(.pyro))
    }

    // MARK: - A test that was not started

    private static let groundTestText = "Ground test not started — the command waited too long"
    private static let servoTestText = "Servo test not started — the command waited too long"

    private func refuse(_ board: BLEDevice, _ test: StartRefusal.Test) {
        board.handleFileOpsFrame(Data([0xD6, test.rawValue, 4]))
    }

    /// The dashboard says it at the top and at the Testing buttons, until it is
    /// closed.
    func testTheDashboardSaysARefusedTestUntilItIsClosed() async throws {
        let board = board(), fleet = fleet(of: board)
        report(board)
        let root = await host(ScrollView {
            ConnectedDashboardView(device: board, fleet: fleet, locationManager: LocationManager(),
                                   activeSheet: .constant(nil))
        })
        // What a scroll view holds is found twice: among its elements and in
        // its subviews.
        func said() -> Int {
            let shown = elements(root.view!).filter { $0.accessibilityLabel == Self.groundTestText }
            return Set(shown.map(ObjectIdentifier.init)).count
        }
        XCTAssertEqual(said(), 0)
        refuse(board, .groundTest)
        await settle()
        XCTAssertEqual(said(), 2, "\(labels(root))")
        board.receive(BoardPower.on.rawValue)
        await settle()
        XCTAssertEqual(said(), 2, "\(labels(root))")
        try await root.tap("Close")
        XCTAssertEqual(said(), 0)
        XCTAssertNil(board.startRefusal)
    }

    /// The next ground test takes it along, as the other tests do
    /// (StartRefusalTests).
    func testAGroundTestTakesTheRefusedOneAlong() async throws {
        let board = board()
        board.fcBoardRev = "V10"
        report(board)
        refuse(board, .simulation)
        let root = await host(TestingControlsView(device: board, activeSheet: .constant(nil)))
        XCTAssertTrue(root.labels.contains("Simulation not started — the command waited too long"), "\(root.labels)")
        try await root.tap("Ground Test")
        XCTAssertTrue(board.groundTestActive)
        XCTAssertNil(board.startRefusal)
        XCTAssertFalse(root.labels.contains { $0.contains("not started") }, "\(root.labels)")
    }

    /// The servo test says its own, below the button that goes on with it, and
    /// goes with that step. Another test's belongs on the dashboard.
    private func assertItIsSaid(on root: UIViewController, of board: BLEDevice, until step: String) async throws {
        refuse(board, .groundTest)
        await settle()
        XCTAssertFalse(root.labels.contains(Self.groundTestText), "\(root.labels)")
        refuse(board, .servoTest)
        await settle()
        XCTAssertTrue(root.labels.contains(Self.servoTestText), "\(root.labels)")
        try await root.tap(step)
        XCTAssertFalse(root.labels.contains(Self.servoTestText), "\(root.labels)")
    }

    func testTheServoTestSaysItUntilTheNextStep() async throws {
        let board = board()
        rocket("Atlas", board: "BOARD1")
        syncer.attach(device: board, store: store)
        report(board)
        await settle()
        let root = await host(ServoTestSheet(device: board))
        try await assertItIsSaid(on: root, of: board, until: "Center All")
    }

    /// The jog under the fin layout is a servo test, too.
    func testTheFinLayoutSaysItUntilTheNextStep() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas", board: "BOARD1")
        let board = connect("TR-R-Test", to: fleet)
        board.fcBoardRev = "V10"
        report(board)
        await settle()
        let root = await host(SettingsView(device: board).environmentObject(fleet))
        try await root.open(.control)
        try await assertItIsSaid(on: root, of: board, until: "+10°")
    }

    // MARK: - The fin test

    /// Its sliders run over the fin travel of the board's own rocket, whichever
    /// one is active, and wait until the board is known to have it. The fins then
    /// go where the sliders are.
    func testTheFinTestIsOverTheFinTravelOfTheBoardsRocket() async throws {
        let synced = board(), other = board()
        var angles: [Data] = []
        synced.commandTap = { if $0 == 24 { angles.append($1) } }
        store.edit(rocket("Atlas", board: "BOARD1")) { $0.finTravelDeg = 30 }
        store.edit(rocket("Borealis", board: "BOARD2")) { $0.finTravelDeg = 80 }
        store.setActive(store.rocketOfBoard("BOARD2"))
        syncer.attach(device: synced, store: store)
        let root = await host(ServoTestSheet(device: synced))
        XCTAssertTrue(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
        var travel = await finTravel(root)
        XCTAssertEqual(travel, [])
        XCTAssertEqual(angles, [])

        report(synced)
        await settle()
        XCTAssertFalse(root.labels.contains(ActiveRocketSyncer.readingText), "\(root.labels)")
        XCTAssertEqual(angles, [Data(count: 8)], "four at 0°, once")
        travel = await finTravel(root)
        XCTAssertEqual(travel, ["-15.0°", "15.0°"])

        report(other, uid: "BOARD2")
        let waiting = await host(ServoTestSheet(device: other))
        XCTAssertTrue(waiting.labels.contains(BoardText.notSynced(board: "Board A")), "\(waiting.labels)")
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

        // What the rocket would refuse does not get to the board, however often
        // it is connected.
        store.edit(store.rocketOfBoard("BOARD1")!) { $0.servoHz = 900 }
        await settle()
        XCTAssertTrue(root.labels.contains("Servo not sent: Frequency must be 40 to 400 Hz. Change it in the rocket's"
                                           + " settings."), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(ServoTestView.unboundRelayReason), "\(root.labels)")
        travel = await finTravel(root)
        XCTAssertEqual(travel, [])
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
    func testABoardInNoRocketOpensNoPyroChannelAndNoFinTest() async throws {
        let board = board()
        var opened: [Int] = []
        board.fcBoardRev = "V10"
        report(board)
        let root = await host(ScrollView {
            PyroChannelsView(device: board, rocket: PyroRocket(name: "Atlas", boardID: nil, channels: nil),
                             ladder: PyroLadder.of(board.telemetry, relayed: false, freshness: .live),
                             open: { opened.append($0) }, test: {})
            TestingControlsView(device: board, activeSheet: .constant(nil))
        })
        try await root.tap("CH 1, Not Read, Trigger unknown", disabled: true)
        try await root.tap("Servo Test", disabled: true)
        await settle()
        XCTAssertEqual(opened, [])

        rocket("Atlas", board: "BOARD1")
        await settle()
        try await root.tap("Servo Test")
        try await root.tap("CH 1, Not Read, Trigger unknown")
        XCTAssertEqual(opened, [1])
    }

    /// What is applied after a run is kept with the rocket the board is in. What
    /// the board only answers, on this screen too, was made before.
    func testTheCalibrationScreenKeepsTheRocketWithARun() async {
        let atlas = rocket("Atlas", board: "BOARD1")
        let board = board()
        report(board)
        _ = await host(NavigationStack { MagCalView(device: board) })
        func shows(_ subType: MagCalSubType, x: Int16) async -> MagCalData? {
            board.magCalStatus = MagCalStatus(
                subType: subType, coverageBins: 26, sampleCount: 1000, instantaneousFieldUT: 48, offsetX: x, offsetY: 5,
                offsetZ: -6, fieldR_uT: 49.5, residualUT: 1.2, rejectCode: .ok, coverageMask: 0,
                liveX_uT: 0, liveY_uT: 0, liveZ_uT: 0, partialMask: 0)
            await settle(0.1)
            return store.calibrations(of: "BOARD1").mag
        }
        var saved = await shows(.applied, x: 7)
        XCTAssertEqual(saved?.offsetX, 7)
        XCTAssertNil(saved?.rocketId)
        for subType in [MagCalSubType.sampling, .review, .verifying] {
            saved = await shows(subType, x: 9)
            XCTAssertEqual(saved?.offsetX, 7, "not accepted yet")
        }
        saved = await shows(.applied, x: 9)
        XCTAssertEqual(saved?.offsetX, 9)
        XCTAssertEqual(saved?.rocketId, atlas)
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
        // The change waits on this phone, so the board would fire by its old ones (#2157 GAP-B2).
        XCTAssertTrue(root.labels.contains(PyroRocket.owedNote), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(PyroRocket.unknownNote), "\(root.labels)")
        func warns() -> Bool { fleet.pyroRocket(on: station, store: store, syncer: syncer).noteWarns }
        XCTAssertTrue(warns())
        // With no channel on, there is nothing to warn of.
        store.edit(atlas) { $0.pyro1Enabled = false }
        XCTAssertFalse(warns())
        store.edit(atlas) { $0.pyro1Enabled = true }
        store.delivered([.pyro], to: "BOARD1")
        await settle()
        XCTAssertTrue(firstTile()?.hasSuffix("2.0s after apogee") == true, "\(root.labels)")
        XCTAssertFalse(root.labels.contains(PyroRocket.unknownNote), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(PyroRocket.owedNote), "\(root.labels)")

        // What the rocket would refuse does not get to the board, however often
        // it is connected.
        store.edit(atlas) { $0.pyro1TriggerValue = 200 }
        await settle()
        XCTAssertTrue(firstTile()?.hasSuffix("Trigger unknown") == true, "\(root.labels)")
        XCTAssertTrue(root.labels.contains("Pyro settings not sent: channel 1's trigger is outside what the rocket"
                                           + " accepts. Change it in the rocket's settings."), "\(root.labels)")
        XCTAssertFalse(root.labels.contains(PyroRocket.unknownNote), "\(root.labels)")
    }

    /// A rocket that nobody set the channels of gets none from a board that has
    /// none stored: the line names the other way, too.
    func testTheLineUnderTheRelayedTilesNamesBothWays() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas", board: "BOARD1")
        let board = connect("TR-R-Test", to: fleet)
        report(board, pyro: ["fnv": false])
        await settle()
        XCTAssertEqual(syncer.syncState, .synced)
        XCTAssertFalse(store.settings(of: store.rocketOfBoard("BOARD1"))!.owned.contains(.pyro))
        drop(board, from: fleet)
        let station = try baseStationHearingBoardA(fleet)
        let root = await host(ScrollView {
            ConnectedDashboardView(device: station, fleet: fleet, locationManager: LocationManager(),
                                   activeSheet: .constant(nil))
        })
        XCTAssertTrue(root.labels.contains("Trigger settings unknown. Connect to this rocket over Bluetooth once to load"
                                           + " them, or set them in its settings."), "\(root.labels)")
    }

    /// Only the out computer's copy of them was read. They are not the rocket's
    /// own, so the board is owed none.
    func testRelayedSettingsThatNobodySetAreNotSaidNotToBeSent() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas", board: "BOARD1")
        let board = connect("TR-R-Test", to: fleet)
        report(board, pyro: ["src": "oc", "fnv": nil, "p1e": true, "p1v": 200.0])
        board.receive(report: "config", ["shz": 900])
        await settle()
        let settings = try XCTUnwrap(store.settings(of: atlas))
        XCTAssertEqual(settings.pyro1TriggerValue, 200)
        XCTAssertEqual(settings.servoHz, 900)
        XCTAssertTrue(settings.owned.isDisjoint(with: [.pyro, .servo]), "\(settings.owned)")
        drop(board, from: fleet)
        let station = try baseStationHearingBoardA(fleet)
        var root = await host(ScrollView {
            ConnectedDashboardView(device: station, fleet: fleet, locationManager: LocationManager(),
                                   activeSheet: .constant(nil))
        })
        XCTAssertTrue(root.labels.contains(PyroRocket.unknownNote), "\(root.labels)")
        XCTAssertFalse(root.labels.contains { $0.contains("not sent") }, "\(root.labels)")
        root = await host(ServoTestSheet(device: station).environmentObject(fleet))
        XCTAssertTrue(root.labels.contains(ServoTestView.unboundRelayReason), "\(root.labels)")
        XCTAssertFalse(root.labels.contains { $0.contains("not sent") }, "\(root.labels)")
    }

    /// After landing the radio is the only link: the card says what to do with
    /// the charges and sends nobody back to Bluetooth for a trigger. What the
    /// radio does not carry is said once, as a fact with nothing to tap (#2157).
    func testALandedRocketOverTheRadioAsksForNoBluetooth() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas", board: "BOARD1")
        let station = try baseStationHearingBoardA(fleet)
        let twoCharges = 5 << 12, noCharge = 1   // the health word: channels 1 and 2 enabled, or none
        for (state, flags, health, title, said, notReported, footer) in [
            ("PRELAUNCH", 0, twoCharges, "Pyro ARMED", false, 0, PyroLadder.radioNoPowerOff),
            ("INFLIGHT", 1601, twoCharges, "Pyro ARMED", false, 2, PyroLadder.radioNoPowerOffFlown),
            ("LANDED", 1601, twoCharges, "Pyro LOCKED", true, 2, PyroLadder.radioNoPowerOffFlown),
            ("LANDED", 1601, noCharge, "Pyro LOCKED", false, 0, PyroLadder.radioNoPowerOffFlown),
        ] {
            station.receive(#"{"rid":1,"run":"Board A","st":"\#(state)","fs":\#(flags),"h":\#(health)}"#)
            let root = await host(ScrollView {
                ConnectedDashboardView(device: station, fleet: fleet, locationManager: LocationManager(),
                                       activeSheet: .constant(nil))
            }, height: 2400)
            let labels = root.labels
            let what = "\(state) \(health): \(labels)"
            XCTAssertTrue(labels.contains(title), what)
            XCTAssertEqual(labels.contains(PyroLadder.firedUnknown), said, what)
            XCTAssertEqual(labels.filter { $0.hasPrefix("CH ") && $0.contains("Not Reported") }.count, notReported, what)
            XCTAssertEqual(labels.filter { $0 == footer }.count, 1, what)
            // The triggers of a board this phone holds no settings of: asked for on the pad only.
            XCTAssertFalse(state != "PRELAUNCH" && labels.contains(PyroRocket.unknownNote), what)
            XCTAssertFalse(labels.contains { $0.contains("FIRED") || $0.contains("Not Fired") || $0 == "Pyro SAFE" }, what)
        }
    }

    /// The rocket's own word on its charges, passed on by the base station
    /// (#2157): the same tiles and lines as on its own link.
    func testARelayedRocketSaysWhichChargesFired() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        rocket("Atlas", board: "BOARD1")
        let station = try baseStationHearingBoardA(fleet)
        for (state, report, tiles, line) in [
            ("INFLIGHT", 0x011, ["CH 1, FIRED"], nil),
            ("LANDED", 0x111, ["CH 1, FIRED", "CH 2, Not Fired"], "CH2 was not fired. Treat its charge as live."),
            ("LANDED", 0x011, ["CH 1, FIRED", "CH 2, Not Reported"],
             "Cannot tell whether CH2 fired. Treat its charge as live."),
            ("LANDED", 0x113, ["CH 1, FIRED", "CH 2, FIRED"], "CH1 and CH2 FIRED."),
        ] as [(String, Int, [String], String?)] {
            station.receive(#"{"rid":1,"run":"Board A","st":"\#(state)","fs":1601,"h":\#(0x100000 | 5 << 12),"pr":\#(report)}"#)
            let root = await host(ScrollView {
                ConnectedDashboardView(device: station, fleet: fleet, locationManager: LocationManager(),
                                       activeSheet: .constant(nil))
            }, height: 2400)
            let labels = root.labels
            for tile in tiles { XCTAssertTrue(labels.contains { $0.hasPrefix(tile) }, "\(tile): \(labels)") }
            if let line { XCTAssertTrue(labels.contains(line), "\(line): \(labels)") }
        }
    }

    /// The base station hears nothing while it scans.
    func testTheFrequencyScanIsNotOfferedWhileTheRocketIsInTheAir() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let station = try baseStationHearingBoardA(fleet)
        for (state, offered) in [("PRELAUNCH", true), ("INFLIGHT", false), ("LANDED", true)] {
            station.receive(#"{"rid":1,"run":"Board A","st":"\#(state)","fs":16,"h":1}"#)
            let root = await host(ScrollView {
                ConnectedDashboardView(device: station, fleet: fleet, locationManager: LocationManager(),
                                       activeSheet: .constant(nil))
            }, height: 2400)
            let button = try XCTUnwrap(elements(root.view!).first { $0.accessibilityLabel == "Frequency Scan" }, state)
            XCTAssertEqual(!button.accessibilityTraits.contains(.notEnabled), offered, state)
        }
    }

    // MARK: - The checklists of a rocket's boards

    /// Both boards of a rocket heard through one base station: the count in the
    /// Readiness card is that of the board on screen, and opens its own list. A
    /// tap on the other board's row brings that one's.
    func testTheChecklistIsThatOfTheBoardOnScreen() async throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        func hears(_ id: Int, _ name: String) {
            station.receive(#"{"rid":\#(id),"run":"\#(name)","st":"READY","fs":0,"h":1}"#)
        }
        hears(1, "Board A")
        let atlas = rocket("Atlas", board: "BOARD1")
        let main = ChecklistID(rocketId: atlas, unitID: "BOARD1"), backup = ChecklistID(rocketId: atlas, unitID: "BOARD2")
        // As the app starts: every list its own steps, and Atlas's is its board's.
        preflight.migrateToStepMenu(rocketIds: [atlas])
        preflight.giveListsToBoards(store.boards)
        preflight.addStep(PreflightItem(title: "Remove the pin"), to: backup)
        var sheet: DashboardSheet?
        let root = await host(dashboard(fleet, sheet: Binding(get: { sheet }, set: { sheet = $0 })))
        func lines() -> [String] { labels(root).filter { $0.hasPrefix("Checklist") } }
        XCTAssertEqual(lines(), ["Checklist complete"], "its settings cannot be checked through a base station")

        know("BOARD2", "Board B", id: 2, in: fleet)
        store.moveBoard("BOARD2", to: atlas)
        hears(2, "Board B")
        await settle()
        XCTAssertEqual(lines(), ["Checklist complete"])
        try press("Checklist complete", in: root)
        XCTAssertEqual(sheet?.id, DashboardSheet.preflight(main).id)

        let other = try XCTUnwrap(labels(root).first { $0.hasPrefix("Atlas, Board B") }, "\(labels(root))")
        try press(other, in: root)
        await settle()
        XCTAssertEqual(station.focusRocketID, 2, "the radio goes with it")
        XCTAssertEqual(lines(), ["Checklist 0/1"])
        try press("Checklist 0/1", in: root)
        XCTAssertEqual(sheet?.id, DashboardSheet.preflight(backup).id)
    }

    /// The base station follows Board A and only Board B is heard, with no fix:
    /// B's row, and its open list, go by each of its frames.
    func testABoardThatIsNotFollowedIsReadFromEachOfItsFrames() async throws {
        let log = logging()
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        know("BOARD2", "Board B", id: 2, in: fleet)
        let atlas = rocket("Atlas", board: "BOARD1")
        store.moveBoard("BOARD2", to: atlas)
        let backup = ChecklistID(rocketId: atlas, unitID: "BOARD2")
        func hears(_ flags: Int) { station.receive(#"{"rid":2,"run":"Board B","st":"READY","fs":\#(flags),"h":1}"#) }
        hears(0)
        let screens: [(String, AnyView)] = [
            ("dashboard", AnyView(dashboard(fleet))),
            ("list", AnyView(checklist(backup, on: fleet))),
        ]
        for (name, screen) in screens {
            preflight.resetRun(for: backup)
            hears(0)
            _ = await host(screen)
            XCTAssertEqual(verified(backup), [], name)
            hears(64)
            await settle(0.1)
            XCTAssertEqual(verified(backup), [log], name)
            XCTAssertEqual(station.focusRocketID, 1)
        }
    }

    /// Given another Board ID, a board stays on the base station's list under
    /// the old one too: two rows, and the one checklist.
    func testABoardUnderItsOldBoardIDToo_hasTwoRows() async throws {
        let fleet = fleet(knowing: [])
        know("aaaa1111", "Board A", id: 1, in: fleet)
        connectBaseStation(to: fleet)
        let station = try XCTUnwrap(fleet.activeDevice)
        rocket("Atlas", board: "aaaa1111")
        for id in [1, 4] {
            station.receive(#"{"rid":\#(id),"rui":"aaaa1111","run":"Board A","st":"READY","fs":64,"h":1}"#)
        }
        XCTAssertEqual(rows(fleet), ["Atlas, Board A", "Atlas, Board A"])
        let root = await host(dashboard(fleet))
        XCTAssertEqual(labels(root).filter { $0.hasPrefix("Checklist") }, ["Checklist complete"])
    }

    /// A rocket's page and the checklist page have a row for each board's list,
    /// and the rocket's own while no board is in it.
    func testEachBoardsChecklistHasARow() async throws {
        let fleet = fleet(knowing: [])
        know("BOARD1", "Board A", id: 1, in: fleet)
        know("BOARD2", "Board B", id: 2, in: fleet)
        let atlas = rocket("Atlas")
        /// Of a page as the app shows it, each once.
        func rows<V: View>(_ page: V) async -> [String] {
            let root = await host(NavigationStack { page }.environmentObject(fleet)
                .modifier(ChecklistsForBoards(profileStore: store, preflight: preflight)))
            var seen: Set<String> = []
            return labels(root).filter { ($0.hasSuffix(" step") || $0.hasSuffix(" steps")) && seen.insert($0).inserted }
        }
        var page = await rows(RocketDetailView(rocketId: atlas)), all = await rows(PreflightMasterView())
        XCTAssertEqual(page, ["Preflight Checklist, 1 step"])
        XCTAssertEqual(all, ["Atlas, 1 step"])

        store.moveBoard("BOARD1", to: atlas)
        store.moveBoard("BOARD2", to: atlas)
        page = await rows(RocketDetailView(rocketId: atlas))
        all = await rows(PreflightMasterView())
        XCTAssertEqual(page, ["Preflight Checklist, Board A, 1 step", "Preflight Checklist, Board B, 0 steps"])
        XCTAssertEqual(all, ["Atlas, Board A, 1 step", "Atlas, Board B, 0 steps"])
    }

    /// The app hands a rocket's list to the board that is in it, at its start
    /// and when one is put in: today's lists go on with the boards they fly on.
    func testTheAppHandsARocketsChecklistToItsBoard() async throws {
        let atlas = rocket("Atlas", board: "BOARD1"), borealis = rocket("Borealis")
        let pin = PreflightItem(title: "Remove the pin")
        preflight.addStep(pin, to: ChecklistID(rocketId: atlas))
        preflight.assign(pin.id, to: ChecklistID(rocketId: borealis))
        preflight.setChecked(pin.id, checked: true, for: ChecklistID(rocketId: atlas))
        _ = await host(Text("App").modifier(ChecklistsForBoards(profileStore: store, preflight: preflight)))

        let first = ChecklistID(rocketId: atlas, unitID: "BOARD1")
        XCTAssertTrue(preflight.effectiveItems(for: first).contains { $0.id == pin.id })
        XCTAssertTrue(preflight.isChecked(pin.id, for: first))
        XCTAssertFalse(preflight.hasSteps(ChecklistID(rocketId: atlas)))

        store.moveBoard("BOARD2", to: borealis)
        await settle()
        let second = ChecklistID(rocketId: borealis, unitID: "BOARD2")
        XCTAssertTrue(preflight.effectiveItems(for: second).contains { $0.id == pin.id })
        XCTAssertFalse(preflight.isChecked(pin.id, for: second))
    }

    /// Which rocket a board heard through a base station is in, by this phone's
    /// list: its row has the rocket's name first, the board's while it is in none.
    func testABoardHeardOverTheRadioIsShownWithItsRocket() throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        XCTAssertEqual(rows(fleet), ["Board A"])
        rocket("Atlas", board: "BOARD1")
        XCTAssertEqual(rows(fleet), ["Atlas, Board A"])

        // This phone has never had the second one.
        station.remoteRockets.append(RemoteRocket(baseStationDeviceID: UUID(), rocketID: 2, unitName: "Board B"))
        XCTAssertEqual(rows(fleet), ["Atlas, Board A", "Board B"])
        know("BOARD2", "Board B", id: 2, in: fleet)
        XCTAssertEqual(rows(fleet), ["Atlas, Board A", "Board B"])
        rocket("Borealis", board: "BOARD2")
        XCTAssertEqual(rows(fleet), ["Atlas, Board A", "Borealis, Board B"])
    }

    /// Until it has sent a name, the board is called by the record that its
    /// rocket is found by, wherever it is named: the board and not "Rocket 1"
    /// over the rocket's name.
    func testABoardHeardWithoutItsNameIsCalledByItsRecord() async throws {
        let fleet = fleet(knowing: [])
        connectBaseStation(to: fleet)
        let station = try XCTUnwrap(fleet.activeDevice)
        station.receive(#"{"rid":1,"st":"READY","fs":16,"h":1,"lat":39.0,"lon":-76.1,"nsat":9}"#)
        rocket("Atlas", board: "BOARD1")
        /// On its row, on the row of a base station that has yet to hear it and
        /// on the map.
        func names() async -> [[String]] {
            let heard = station.remoteRockets
            station.remoteRockets = []
            let listening = await host(PinnedRowsView(fleet: fleet, locationManager: LocationManager()))
            let onListening = labels(listening)
            station.remoteRockets = heard
            let pins = MapView.rocketPins(for: fleet.scopedRockets, fixes: fleet.lastValidRocketFixes,
                                          focused: nil) { _ in nil }
            return [rows(fleet), onListening, pins.map(\.title)].map { shown in
                ["Rocket 1", "Board ID 1", "Bench 2", "Booster"].filter { name in shown.contains { $0.contains(name) } }
            }
        }
        var shown = await names()
        XCTAssertEqual(shown, Array(repeating: ["Board ID 1"], count: 3))
        know("BOARD1", "Bench 2", id: 1, in: fleet)
        shown = await names()
        XCTAssertEqual(shown, Array(repeating: ["Bench 2"], count: 3))
        // Of two on the ID it may be either.
        know("BOARD2", "Board B", id: 1, in: fleet)
        shown = await names()
        XCTAssertEqual(shown, Array(repeating: ["Board ID 1"], count: 3))
        station.receive(#"{"rid":1,"run":"Booster","st":"READY","fs":16,"h":1,"lat":39.0,"lon":-76.1,"nsat":9}"#)
        shown = await names()
        XCTAssertEqual(shown, [["Booster"], ["Board ID 1"], ["Booster"]])
    }

    /// Of two boards with one Board ID it is the one with the name; with
    /// neither's, nobody knows which.
    func testOfTwoBoardsWithOneIDItIsTheOneWithTheName() async throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        know("BOARD2", "Board B", id: 1, in: fleet)
        rocket("Atlas", board: "BOARD1")
        rocket("Borealis", board: "BOARD2")
        for (name, expected) in [("Board B", "Borealis, Board B"), ("Board A", "Atlas, Board A"), ("Board C", "Board C")] {
            station.remoteRockets = [RemoteRocket(baseStationDeviceID: UUID(), rocketID: 1, unitName: name)]
            XCTAssertEqual(rows(fleet), [expected])
        }
    }

    /// Two of the phone's boards are on one Board ID, and the base station
    /// hears both: it relays their names in turn, about once a second. No rocket
    /// then, or the row would flip between theirs, whichever name came last.
    /// With one of them on the ID the other board is not the phone's, and the
    /// name says when it is ours.
    func testNoRocketIsShownWhileTwoBoardsOfThePhoneShareABoardID() async throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        know("BOARD2", "Board B", id: 1, in: fleet)
        rocket("Atlas", board: "BOARD1")
        rocket("Borealis", board: "BOARD2")
        func hears(_ name: String, shared: Bool) {
            let heard = RemoteRocket(baseStationDeviceID: UUID(), rocketID: 1, unitName: name)
            heard.telemetry.duplicate_id = shared ? 1 : nil
            station.remoteRockets = [heard]
        }
        for name in ["Board A", "Board B"] {
            hears(name, shared: true)
            XCTAssertTrue(station.focusedRocketIDShared)
            XCTAssertEqual(rows(fleet), [name])
            let root = await host(dashboard(fleet))
            XCTAssertTrue(labels(root).contains { $0.hasPrefix("Two boards may be using board ID 1") }, "\(labels(root))")
        }
        // It hears one of them again.
        hears("Board B", shared: false)
        XCTAssertEqual(rows(fleet), ["Borealis, Board B"])

        // The other board on the ID is somebody else's.
        know("BOARD2", "Board B", id: 2, in: fleet)
        hears("Board A", shared: true)
        XCTAssertEqual(rows(fleet), ["Atlas, Board A"])
    }

    /// An older base station does not say that an ID is shared: the names it
    /// relays do.
    func testNoRocketIsShownWhileTheRelayedNameAlternates() throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        know("BOARD2", "Board B", id: 1, in: fleet)
        rocket("Atlas", board: "BOARD1")
        rocket("Borealis", board: "BOARD2")
        func hears(_ name: String) { station.receive(#"{"rid":1,"run":"\#(name)","st":"READY","fs":16,"h":1}"#) }
        hears("Board A")
        XCTAssertEqual(rows(fleet), ["Atlas, Board A"])
        hears("Board B")
        hears("Board A")
        XCTAssertNil(station.telemetry.duplicate_id)
        XCTAssertEqual(rows(fleet), ["Board A"])
    }

    /// A row goes by its own board's flag, not by that of the board the base
    /// station follows.
    func testTheRowOfABoardGoesByItsOwnBoardID() throws {
        let fleet = fleet(knowing: [])
        let station = try baseStationHearingBoardA(fleet)
        know("BOARD2", "Board B", id: 1, in: fleet)
        know("BOARD3", "Board C", id: 3, in: fleet)
        for (name, board) in [("Atlas", "BOARD1"), ("Borealis", "BOARD2"), ("Comet", "BOARD3")] {
            rocket(name, board: board)
        }
        let followed = try XCTUnwrap(station.remoteRockets.first)
        let other = RemoteRocket(baseStationDeviceID: UUID(), rocketID: 3, unitName: "Board C")
        station.remoteRockets.append(other)
        followed.telemetry.duplicate_id = 1
        XCTAssertEqual(rows(fleet), ["Board A", "Comet, Board C"])
        followed.telemetry.duplicate_id = nil
        other.telemetry.duplicate_id = 1
        XCTAssertEqual(rows(fleet), ["Atlas, Board A", "Comet, Board C"], "one board is on Board ID 3")
        know("BOARD4", "Board D", id: 3, in: fleet)
        XCTAssertEqual(rows(fleet), ["Atlas, Board A", "Board C"], "two are")
    }

    /// The connected dashboard: its rows, and the cards of the rocket on screen.
    /// Those are not in a ScrollView here: what is in one is listed twice.
    private func dashboard(_ fleet: BLEFleet, sheet: Binding<DashboardSheet?> = .constant(nil)) -> some View {
        VStack {
            PinnedRowsView(fleet: fleet, locationManager: LocationManager())
            ConnectedFleetView(fleet: fleet, locationManager: LocationManager(), activeSheet: sheet)
        }
        .environmentObject(fleet)
    }

    /// What the rows are called, from the top: the rocket, and its board.
    private func rows(_ fleet: BLEFleet) -> [String] {
        fleet.namedRows(store: store, syncer: syncer, phone: nil, now: Date()).map {
            [$0.name, $0.board].compactMap { $0 }.joined(separator: ", ")
        }
    }

    /// The pyro card in each of its states, on the narrowest phone (375 pt, less
    /// the dashboard's padding): test pictures, kept with the results (#2157).
    func testPicturesOfThePyroCard() async throws {
        let fleet = fleet(knowing: ["BOARD1"])
        let atlas = rocket("Atlas", board: "BOARD1")
        store.edit(atlas) {
            $0.pyro1Enabled = true; $0.pyro1TriggerMode = 0; $0.pyro1TriggerValue = 1
            $0.pyro2Enabled = true; $0.pyro2TriggerMode = 1; $0.pyro2TriggerValue = 213.36
        }
        let station = try baseStationHearingBoardA(fleet)
        let direct = board()
        report(direct, pyro: ["p1e": true, "p1m": 0, "p1v": 1.0, "p2e": true, "p2m": 1, "p2v": 213.36])
        // CH1 and CH2 with a charge on each, CH3 and CH4 not read.
        let h = 5 << 12 | 5 << 24 | 0x100555
        func picture(_ name: String, _ device: BLEDevice, _ frame: String, silent: TimeInterval? = nil) throws {
            device.receive(frame)
            let seen = Date()
            if let silent { now = now.addingTimeInterval(silent) }
            let ladder = PyroLadder.of(
                device.telemetry, relayed: device.isBaseStation,
                freshness: silent == nil ? .live : .lost(lastSeen: seen.addingTimeInterval(-silent!)))
            var rocket = fleet.pyroRocket(on: device, store: store, syncer: syncer)
            if !device.isBaseStation {
                rocket = PyroRocket(name: "Atlas", boardID: nil,
                                    channels: ActiveRocketSyncer.pyroChannels(try XCTUnwrap(store.settings(of: atlas))))
            }
            let renderer = ImageRenderer(content: PyroChannelsView(
                device: device, rocket: rocket, ladder: ladder, open: { _ in }, test: {})
                .environmentObject(store)
                .environmentObject(syncer)
                .defaultAppStorage(defaults)
                .frame(width: 343)
                .background(Color(.systemBackground)))
            renderer.scale = 2
            let image = try XCTUnwrap(renderer.uiImage, name)
            XCTAssertGreaterThan(image.size.height, 200, name)
            let attachment = XCTAttachment(image: image)
            attachment.name = "pyro_card_\(name)"
            attachment.lifetime = .keepAlways
            add(attachment)
        }
        try picture("g_radio_owed", station, #"{"rid":1,"run":"Board A","st":"PRELAUNCH","fs":16,"h":\#(h)}"#)
        store.delivered([.pyro], to: "BOARD1")
        try picture("a_safe", direct, #"{"st":"READY","fs":0,"h":\#(h)}"#)
        try picture("b_armed", direct, #"{"st":"PRELAUNCH","fs":16,"h":\#(h)}"#)
        try picture("c_firing", direct, #"{"st":"PRELAUNCH","fs":16,"ps":1,"h":\#(h)}"#)
        try picture("d_descent", direct, #"{"st":"INFLIGHT","fs":1617,"ps":4,"h":\#(h)}"#)
        try picture("e_locked", direct, #"{"st":"LANDED","fs":1617,"ps":4,"h":\#(h)}"#)
        try picture("f_locked_sim", direct, #"{"st":"LANDED","fs":1873,"ps":20,"h":\#(h)}"#)
        try picture("h_radio_pad", station, #"{"rid":1,"run":"Board A","st":"PRELAUNCH","fs":16,"h":\#(h)}"#)
        try picture("i_radio_landed", station, #"{"rid":1,"run":"Board A","st":"LANDED","fs":1601,"h":\#(h)}"#)
        try picture("j_not_known", direct, #"{"st":"PRELAUNCH","fs":16,"h":\#(h)}"#, silent: 90)
    }

    /// Not while its board is in no rocket: the channels are the rocket's, and
    /// the tiles open nothing.
    func testTheNoteOfAFlightComputerWithNoPyroConfig() async throws {
        let board = board()
        report(board, pyro: ["fnv": false])
        let root = await host(PyroChannelsView(
            device: board, rocket: PyroRocket(name: "Atlas", boardID: nil, channels: nil),
            ladder: PyroLadder.of(board.telemetry, relayed: false, freshness: .live), open: { _ in }, test: {}))
        let note = "Flight computer has no deployment settings. Set a channel to store them."
        XCTAssertFalse(root.labels.contains(note), "\(root.labels)")
        rocket("Atlas", board: "BOARD1")
        await settle()
        XCTAssertTrue(root.labels.contains(note), "\(root.labels)")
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

    /// A fleet with these boards on it, which leaves the syncer alone.
    private func fleet(of boards: BLEDevice...) -> BLEFleet {
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        fleet.devices = boards
        return fleet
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

    @discardableResult
    private func connectBaseStation(to fleet: BLEFleet) -> BLEDevice {
        let station = connect("TR-B-Test", to: fleet)
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        return station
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
            await settle()
        }
        XCTFail("\(asked(on: root))", line: line)
    }

    /// Closes the sheet over `root` as a swipe does.
    private func close(_ root: UIViewController) async {
        guard let sheet = root.presentedViewController, let presentation = sheet.presentationController else { return }
        sheet.dismiss(animated: false)
        await settle(0.15)
        presentation.delegate?.presentationControllerDidDismiss?(presentation)
        await settle(0.5)
    }

    private func press(_ label: String, in root: UIViewController) throws {
        let button = try XCTUnwrap(elements(root.view!).first { $0.accessibilityLabel == label }, "\(labels(root))")
        XCTAssertTrue(button.accessibilityActivate())
    }

    /// A link that came up, through the fleet: a new one, or `link` again.
    @discardableResult
    private func connect(_ name: String, to fleet: BLEFleet, link: UUID = UUID()) -> BLEDevice {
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

    /// High enough for a List to build every row of Settings.
    private func host<V: View>(_ view: V, height: CGFloat = 5000) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: height)
        let controller = UIHostingController(rootView: view
            .environmentObject(store)
            .environmentObject(syncer)
            .environmentObject(preflight)
            .environmentObject(BLEFleet())
            // Not the simulator's own network.
            .defaultAppStorage(defaults))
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
}
