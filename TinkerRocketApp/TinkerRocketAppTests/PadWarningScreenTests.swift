//
//  PadWarningScreenTests.swift
//  TinkerRocketAppTests
//
//  What the dashboard and the checklist say of a pad warning, of a board whose
//  two computers run different firmware, and of a simulated flight (#2157
//  T01-S4, GAP-U6, T07-S2). The rules and the words are both apps'
//  (PadWarningCasesTests); these are the screens that show them. Hosted, and
//  async for the teardown (iOS 26.2, see SettingsNavigationTests).
//  Android twin: PadWarningsScreenTest.kt.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class PadWarningScreenTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?
    private var store: RocketProfileStore!
    private var preflight: PreflightStore!
    private var syncer: ActiveRocketSyncer!
    private var fleet: BLEFleet!

    /// Every sensor good, a pack, a fix, and no pyro channel enabled.
    private static let good = #""vol":8.1,"nsat":12,"h":\#(0x100555)"#
    private static let oneCommit = ("eb631a18-v10+20261209-1141", "eb631a18-fc+20261209-1140")
    private static let twoCommits = ("eb631a18-v10+20261209-1141", "0d60c322-fc+20261201-0900")

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("PadWarningScreenTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "PadWarningScreenTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        preflight = PreflightStore(directory: directory.appendingPathComponent("preflight"))
        syncer = ActiveRocketSyncer()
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

    // MARK: - A simulated flight

    /// The banner before every card, the tag in the rocket's row, and after
    /// the landing that Stop is what makes the rocket ready again.
    func testASimulatedFlightIsSaidInTheBannerAndInTheRow() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        var sent: [UInt8] = []
        board.commandTap = { command, _ in sent.append(command) }
        report(board)
        func row() -> String { root.labels.first { $0.hasPrefix("Atlas") } ?? "" }

        try await says(board, #"{"st":"PRELAUNCH","fs":16,\#(Self.good)}"#, on: root) { row().contains("Ready to fly") }
        XCTAssertFalse(root.labels.contains("SIM MODE"), "\(root.labels)")
        XCTAssertFalse(row().contains(SimBanner.tagSpoken), row())

        try await says(board, #"{"st":"PRELAUNCH","fs":272,\#(Self.good)}"#, on: root) { root.labels.contains("SIM MODE") }
        XCTAssertTrue(root.labels.contains("Simulated flight. The rocket is not moving."), "\(root.labels)")
        XCTAssertTrue(root.buttons.contains(SimBanner.stopSpoken), "\(root.buttons)")
        XCTAssertTrue(row().contains(SimBanner.tagSpoken), row())
        // Before every card.
        let banner = try root.element("SIM MODE").accessibilityFrame
        let card = try root.element("Readiness").accessibilityFrame
        XCTAssertLessThanOrEqual(banner.maxY, card.minY)

        try await says(board, #"{"st":"INFLIGHT","fs":337,\#(Self.good)}"#, on: root) { row().contains("Boost") }
        XCTAssertTrue(root.labels.contains("SIM MODE"), "\(root.labels)")
        XCTAssertTrue(row().contains(SimBanner.tagSpoken), row())

        try await says(board, #"{"st":"LANDED","fs":1873,\#(Self.good)}"#, on: root) { root.labels.contains("SIM FINISHED") }
        XCTAssertTrue(root.labels.contains("The simulated flight has landed. Press Stop before you fly."), "\(root.labels)")
        XCTAssertFalse(root.labels.contains("SIM MODE"), "\(root.labels)")

        try await root.tap(SimBanner.stopSpoken)
        XCTAssertEqual(sent.filter { $0 == 7 }.count, 1, "\(sent)")
        try await says(board, #"{"st":"READY","fs":16,\#(Self.good)}"#, on: root) { !root.labels.contains("SIM FINISHED") }
        XCTAssertFalse(root.labels.contains("SIM MODE"), "\(root.labels)")
    }

    // MARK: - A board whose two computers run different firmware

    /// On the pad it is a reason of the verdict; with the flight computer off,
    /// a line of the Attention list.
    func testTwoComputersOnDifferentFirmwareAreNotReady() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        func row() -> String { root.labels.first { $0.hasPrefix("Atlas") } ?? "" }
        func count(_ text: String) -> Int { root.labels.filter { $0.contains(text) }.count }
        let pad = #"{"st":"PRELAUNCH","fs":16,\#(Self.good)}"#

        try await says(board, pad, on: root) { row().contains("Ready to fly") }
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.twoCommits
        try await says(board, pad, on: root) { row().contains("Not ready — \(BoardFirmware.differs.short)") }
        // Not said twice: it is under the row.
        XCTAssertEqual(count(BoardFirmware.differs.text), 0, "\(root.labels)")

        try await says(board, #"{"st":"READY","fs":0}"#, on: root) { count(BoardFirmware.differs.text) == 1 }
        XCTAssertTrue(row().contains("Flight computer off"), row())

        // An update that this phone left unfinished comes first, whatever the board says it runs.
        RocketUpdateStore.shared.setRunning("BOARD1", true)
        try await says(board, #"{"st":"READY","fs":0}"#, on: root) { count(BoardFirmware.unfinished.text) == 1 }
        XCTAssertEqual(count(BoardFirmware.differs.text), 0, "\(root.labels)")
        try await says(board, pad, on: root) { row().contains("Not ready — \(BoardFirmware.unfinished.short)") }
        RocketUpdateStore.shared.setRunning("BOARD1", false)

        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        try await says(board, pad, on: root) { row().contains("Ready to fly") }
        XCTAssertEqual(count(BoardFirmware.differs.text), 0, "\(root.labels)")
    }

    /// "Board settings confirmed" stays open, though every setting is on the
    /// board (GAP-U6).
    func testTwoComputersOnDifferentFirmwareKeepTheSettingsStepOpen() async throws {
        let atlas = store.addRocket(name: "Atlas").id
        provision("BOARD1", in: atlas)
        _ = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        for _ in 0..<40 where syncer.state(of: board, in: atlas) != .synced { await settle(0.05) }
        XCTAssertEqual(syncer.state(of: board, in: atlas), .synced)

        func step() throws -> PreflightAutoStatus? {
            let link = BoardLink(board)
            let flown = try XCTUnwrap(store.flownRocket(by: link, in: fleet))
            let ctx = PreflightAutoContext.live(link: link, flown: flown, fleet: fleet, syncer: syncer,
                                                owedSettings: nil)
            return PreflightChecklist.autoStatus(.settingsSynced, in: ctx)
        }
        XCTAssertEqual(try step(), .satisfied)
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.twoCommits
        XCTAssertEqual(try step(), .pending(BoardFirmware.differs.text))
        (board.firmwareVersion, board.fcFirmwareVersion) = Self.oneCommit
        RocketUpdateStore.shared.setRunning("BOARD1", true)
        XCTAssertEqual(try step(), .pending(BoardFirmware.unfinished.text))
        RocketUpdateStore.shared.setRunning("BOARD1", false)
        XCTAssertEqual(try step(), .satisfied)
    }

    // MARK: - The Attention list

    /// Each line says what to do, and a line that Settings mends opens it.
    func testTheLinesOfTheListSayWhatToDo() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        board.receive(report: "config", ["ltxd": true])
        let radioOff = LoraDot.switchedOff.detail.why + " " + LoraDot.switchedOff.detail.fix
        let frame = #"{"st":"PRELAUNCH","fs":16,"hu":3,"scap":0.42,"mst":2,\#(Self.good)}"#
        try await says(board, frame, on: root) { root.labels.contains(radioOff) }
        for line in ["Hold-up capacitor not detected. " + PadNotes.holdupFix,
                     "Radio daughterboard not answering — no LoRa. " + PadNotes.radioBoardFix] {
            XCTAssertTrue(root.labels.contains(line), "\(line): \(root.labels)")
        }
        // Orange under a green verdict: none of them is a reason of it.
        XCTAssertTrue(root.labels.contains { $0.hasPrefix("Atlas") && $0.contains("Ready to fly") }, "\(root.labels)")
        XCTAssertTrue(root.buttons.contains(radioOff), "it opens Settings: \(root.buttons)")
        XCTAssertFalse(root.buttons.contains { $0.hasPrefix("Hold-up capacitor") }, "nothing in Settings mends it")
    }

    /// `T10-S6`: a new rocket has no LoRa region, and its radio is off until it
    /// gets one. The list says so and opens Settings; with a region it is gone.
    func testARocketWithNoRegionSaysThatItsRadioIsOff() async throws {
        provision("BOARD1", in: store.addRocket(name: "Atlas").id)
        let root = await host()
        let board = connect("TR-R-Test")
        board.commandTap = { _, _ in }
        report(board)
        let line = LoraDot.noRegion.detail.why + " " + LoraDot.noRegion.detail.fix
        let frame = #"{"st":"PRELAUNCH","fs":16,\#(Self.good)}"#
        board.receive(report: "config_region", ["lrg": 0])
        try await says(board, frame, on: root) { root.labels.contains(line) }
        XCTAssertTrue(root.buttons.contains(line), "it opens Settings: \(root.buttons)")
        board.receive(report: "config_region", ["lrg": 1])
        try await says(board, frame, on: root) { !root.labels.contains(line) }
    }

    // MARK: - Setup

    /// The frame, again until the screen shows what it brings: old data has
    /// no verdict, and the machine can stall between a frame and its check.
    private func says(_ board: BLEDevice, _ frame: String, on root: UIViewController,
                      until shown: () -> Bool, line: UInt = #line) async throws {
        for _ in 0..<60 {
            board.receive(frame)
            await settle(0.05)
            if shown() { return }
        }
        XCTFail("\(frame): \(root.labels)", line: line)
    }

    /// A flight computer that this phone has set up.
    private func provision(_ unitID: String, in rocket: UUID) {
        fleet.knownDevices.markProvisioned(unitID)
        store.moveBoard(unitID, to: rocket)
    }

    /// A link that came up, through the fleet. Its clock runs an hour ahead of
    /// the dashboard's, so that what it sent does not go old while the machine
    /// stalls (DashboardTests).
    private func connect(_ name: String) -> BLEDevice {
        let link = UUID()
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        device.nowProvider = { Date().addingTimeInterval(3600) }
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    /// The board runs and reports the settings of a factory-new one.
    private func report(_ board: BLEDevice) {
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config")
        board.receive(report: "config_pyro")
        board.receive(report: "config_identity", ["uid": "BOARD1", "un": "Board A", "rid": UInt8(1)])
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
}
