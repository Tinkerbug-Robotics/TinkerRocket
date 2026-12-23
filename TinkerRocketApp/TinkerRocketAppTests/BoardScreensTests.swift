//
//  BoardScreensTests.swift
//  TinkerRocketAppTests
//
//  What the screens of a connected board show of its rocket: the pre-flight
//  page, the dashboard's line to it and its rocket card go by the board on
//  screen, whichever one is being synced, and the pyro fields wait for the
//  limits of a channel that fires on the way up. And what the app asks about a
//  board that connects. Hosted, and async for the teardown (iOS 26.2, see
//  SettingsNavigationTests).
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

        let station = BLEDevice(peripheral: nil, name: "TR-B-Test")
        station.isConnected = true
        shown = labels(await host(ActiveRocketHeader(device: station))).joined(separator: "\n")
        XCTAssertTrue(shown.contains("Atlas"), "a base station's is of the active rocket: \(shown)")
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
        var shown = labels(await host(Form { RocketSyncSection(device: board) }))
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
        let tabs = try XCTUnwrap(views(UISegmentedControl.self, in: root.view).first, "no tabs")
        tabs.selectedSegmentIndex = try XCTUnwrap((0..<tabs.numberOfSegments).first {
            tabs.titleForSegment(at: $0) == "Pyro"
        }, "no Pyro tab")
        tabs.sendActions(for: .valueChanged)
        await settle()
        XCTAssertTrue(labels(root).contains(ActiveRocketSyncer.readingText), "\(labels(root))")
        XCTAssertFalse(labels(root).contains("Pyro Channel 1"), "\(labels(root))")

        board.receive(report: "config_pyro_lim", ["p1te": 50])
        await settle()
        XCTAssertTrue(labels(root).contains("Pyro Channel 1"), "\(labels(root))")
        XCTAssertEqual(delayAndTilts(root), ["1.50", "50", "25"])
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
