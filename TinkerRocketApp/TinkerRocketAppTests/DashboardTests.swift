//
//  DashboardTests.swift
//  TinkerRocketAppTests
//
//  The whole dashboard, over a fleet that the test connects boards to. What its
//  parts do is tested with each of them; here is that the dashboard has them and
//  joins them up: the lines of the front page, the questions about a board that
//  connects, the settings sync, and whose settings and checklist it opens.
//  Hosted, and async for the teardown (iOS 26.2, see SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class DashboardTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var store: RocketProfileStore!
    private var preflight: PreflightStore!
    private var syncer: ActiveRocketSyncer!
    private var fleet: BLEFleet!

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("DashboardTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "DashboardTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        syncer = ActiveRocketSyncer()
        openApp()
    }

    /// The app is started. A second time it knows of the boards and their
    /// rockets what it wrote down before.
    private func openApp() {
        syncer.detach()
        store = RocketProfileStore(directory: directory.appendingPathComponent("rockets"), defaults: defaults)
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
    }

    override func tearDown() async throws {
        RocketUpdateStore.shared.setRunning("BOARD1", false)
        syncer.detach()
        fleet.disconnectAll()
        window?.rootViewController?.presentedViewController?.dismiss(animated: false)
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    func testTheFrontPageSaysWhichBoardLeftItsRocket() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        fleet.knownDevices.deviceDidReportIdentity(unitID: "BOARD1", name: "Board A", deviceType: .rocket, networkID: 5,
                                                   rocketID: 1, pusher: nil)
        store.unassignBoard("BOARD1", reason: .differed)
        let root = await host()
        XCTAssertTrue(root.labels.contains(BoardText.leftRocket(board: "Board A", rocket: "Atlas")), "\(root.labels)")
    }

    func testABoardThatConnectsIsAskedAbout() async throws {
        let root = await host()
        report(connect("TR-R-Test"))
        await waitForSheet("Hardware ID: BOARD1", on: root)
    }

    func testABoardIsSyncedAndItsRocketIsOnTheDashboard() async throws {
        let atlas = rocket("Atlas")
        provision("BOARD1", in: atlas)
        store.edit(atlas) { $0.pidKp = 0.55 }
        let root = await host()
        let board = connect("TR-R-Test")
        var sent: [UInt8] = []
        board.commandTap = { command, _ in sent.append(command) }
        report(board)
        await settle(0.5)
        XCTAssertTrue(syncer.isAttached(board))
        XCTAssertTrue(sent.contains(13), "its PID gains: \(sent)")
        XCTAssertTrue(root.labels.contains { $0.hasPrefix("Current Rocket, Atlas, Board A") }, "\(root.labels)")
    }

    /// While a firmware update runs on the board it is sent nothing. The board
    /// sends no word of that, so it is the dashboard that has the sync look
    /// again: its line says why the change waits.
    func testTheSyncLooksAgainWhenAnUpdateRuns() async throws {
        let atlas = rocket("Atlas")
        provision("BOARD1", in: atlas)
        let root = await host()
        let board = connect("TR-R-Test")
        board.tapAnswersWrites = false
        board.commandTap = { _, _ in }
        report(board)
        store.edit(atlas) { $0.pidKp = 0.55 }
        await settle()
        XCTAssertEqual(syncer.syncState, .sending([.pid]))
        RocketUpdateStore.shared.setRunning("BOARD1", true)
        await settle()
        XCTAssertEqual(syncer.syncState, .failed(ActiveRocketSyncer.heldText))
        XCTAssertTrue(root.labels.contains { $0.contains(ActiveRocketSyncer.heldText) }, "\(root.labels)")
    }

    /// My Devices is gone, or can't be read. The boards that are in rockets are
    /// in it again, all of them. With the one alone that connects first, the
    /// next start would take the others for forgotten, and out of their rockets.
    func testTheBoardsInRocketsAreInMyDevicesAgainWhenItCannotBeRead() async throws {
        for stored in [nil, Data("[{}]".utf8)] {
            let atlas = rocket("Atlas"), borealis = rocket("Borealis")
            provision("BOARD1", in: atlas)
            provision("BOARD2", in: borealis)
            fleet.knownDevices.markProvisioned("BOARD3")
            store.moveBoard("BOARD3", to: atlas)
            store.unassignBoard("BOARD3")
            defaults.set(stored, forKey: "knownDevices.v1")
            openApp()
            _ = await host()
            report(connect("TR-R-Test"))
            await settle()

            openApp()
            XCTAssertEqual(store.rocketOfBoard("BOARD1"), atlas)
            XCTAssertEqual(store.rocketOfBoard("BOARD2"), borealis)
            XCTAssertEqual(fleet.knownDevices.devices.map(\.unitID).sorted(), ["BOARD1", "BOARD2"])
            XCTAssertTrue(fleet.knownDevices.devices.allSatisfy { $0.provisioned && $0.deviceType == .rocket })

            fleet.knownDevices.forget("BOARD2")
            openApp()
            XCTAssertNil(store.rocketOfBoard("BOARD2"), "forgotten")
            XCTAssertEqual(store.rocketOfBoard("BOARD1"), atlas)
        }
    }

    /// The toolbar's gear is the base station's beside a board connected
    /// directly, which has its settings in its own section.
    func testTheBoardsSettingsOpenBesideABaseStation() async throws {
        provision("BOARD1", in: rocket("Atlas"))
        let root = await host()
        let board = connect("TR-R-Test")
        report(board)
        await settle()
        XCTAssertTrue(fleet.toolbarDevice === board)
        XCTAssertFalse(root.buttons.contains("Board Settings"), "the gear is its own: \(root.buttons)")

        let station = connect("TR-B-Test")
        station.receive(report: "config_identity", ["uid": "BASE1", "dt": "B"])
        await settle()
        XCTAssertTrue(fleet.toolbarDevice === station)
        try await root.tap("Board Settings")
        await waitForSheet("Send All Settings to Board", on: root)
        let sheet = try XCTUnwrap(root.presentedViewController)
        XCTAssertTrue(sheet.labels.isSuperset(of: ["Board", "Calibration", "Network", "Radio"]), "\(sheet.labels)")
        XCTAssertEqual(fleet.openedLink, board.peripheralID)
        XCTAssertTrue(fleet.toolbarDevice === station)
    }

    /// Of two boards connected directly one is synced at a time. What is opened
    /// of the other one is about that board, and has it synced: its checklist,
    /// also when both are in one rocket, and the settings.
    func testWhatABoardsSectionOpensIsAboutThatBoard() async throws {
        preflight.addMasterItem(.auto(.loggingActive))
        let atlas = rocket("Atlas")
        for unit in ["BOARD1", "BOARD2"] { provision(unit, in: atlas) }
        let root = await host()
        let first = connect("TR-R-Test"), second = connect("TR-R-Test")
        // The first one has yet to report its settings. Only the second one logs.
        first.receive(BoardPower.on.rawValue)
        first.receive(report: "config_identity", ["uid": "BOARD1"])
        report(second, uid: "BOARD2", name: "Board B", id: 2)
        second.receive(#"{"st":"READY","fs":80}"#)
        await settle()
        XCTAssertTrue(syncer.isAttached(first))
        XCTAssertTrue(fleet.toolbarDevice === first)

        XCTAssertTrue(root.labels.contains { $0.hasPrefix("Atlas \u{00B7} ") && $0.hasSuffix(", 0/1") }, "\(root.labels)")
        try await root.tap("Atlas \u{00B7} Board B, Complete")
        await waitForSheet("All 1 steps complete", on: root)
        XCTAssertTrue(syncer.isAttached(second))
        XCTAssertEqual(fleet.openedLink, second.peripheralID)
        try await XCTUnwrap(root.presentedViewController).tap("Close")
        await settle(0.5)
        XCTAssertNil(root.presentedViewController)
        XCTAssertTrue(fleet.toolbarDevice === second, "it stays the active one")

        try await root.tap("Board Settings")
        await waitForSheet(ActiveRocketSyncer.readingText, on: root)
        XCTAssertTrue(syncer.isAttached(first))
        XCTAssertEqual(fleet.openedLink, first.peripheralID)
    }

    // MARK: - Setup

    private func rocket(_ name: String) -> UUID { store.addRocket(name: name).id }

    /// A flight computer that this phone has set up.
    private func provision(_ unitID: String, in rocket: UUID) {
        fleet.knownDevices.markProvisioned(unitID)
        store.moveBoard(unitID, to: rocket)
    }

    /// A link that came up, through the fleet.
    private func connect(_ name: String) -> BLEDevice {
        let link = UUID()
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    /// The board runs and reports the settings of a factory-new one.
    private func report(_ board: BLEDevice, uid: String = "BOARD1", name: String = "Board A", id: UInt8 = 1) {
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config")
        board.receive(report: "config_pyro")
        board.receive(report: "config_identity", ["uid": uid, "un": name, "rid": id])
    }

    /// Waits until the sheet over `root` is up and says `text`.
    private func waitForSheet(_ text: String, on root: UIViewController, line: UInt = #line) async {
        for _ in 0..<200 {
            if let sheet = root.presentedViewController, !sheet.isBeingPresented, sheet.labels.contains(text) { return }
            await settle(0.05)
        }
        XCTFail("\(root.presentedViewController?.labels ?? [])", line: line)
    }

    private func host() async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 2400)
        let controller = UIHostingController(rootView: DashboardView(fleet: self.fleet)
            .environmentObject(store)
            .environmentObject(syncer)
            .environmentObject(preflight)
            .defaultAppStorage(defaults))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(0.5)
        return controller
    }

    private func settle(_ seconds: TimeInterval = 0.25) async {
        try? await Task.sleep(nanoseconds: UInt64(seconds * 1_000_000_000))
    }
}
